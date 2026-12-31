# FMX-G GPU 计算单元架构手册 (`v2026.12.31` / v2)

`FMX-G` 是面向边缘 AI 与通用并行计算的可综合 Verilog-2005 **Compute-First SIMT/SIMD GPU** 架构家族。参考实现 `FMX-G Nano v2`（`rtl/fmx_g_nano.v`）在 v1 基础上完成了三项面向流片与高主频的关键升级：**3 级流水线算术单元**（`VMUL` / `VMAC` / `VDOT4`）、**无异步复位的同步 1RW SRAM 映射**，以及**集成 2D 跨步 Tile DMA 引擎**（带硬件 `arena_limit` 边界保护）。

## 1. 家族扩展谱系（Nano v2 / Pro / Ultra）

| 规格参数 | `FMX-G Nano v2`（当前 RTL） | `FMX-G Pro`（规划） | `FMX-G Ultra`（规划） |
| :--- | :---: | :---: | :---: |
| 计算单元 (CU) 数 | 1 | 4 | 16 |
| 每 CU `LANES` | 8 | 16 | 32 |
| 每 CU `NUM_WARPS` | 4 | 8 | 16 |
| 共享内存 `SHM_WORDS` | 1024 (4 KB, Sync 1RW) | 4096 (16 KB) | 16384 (64 KB) |
| Bank 数量 | 8（与 `LANES` 对齐） | 16 | 32 |
| 向量寄存器堆 | 16 × 32b/lane/warp (2 KB, Sync 1RW) | 32 × 32b/lane/warp | 32 × 32b/lane/warp |
| 算术流水线 | 3 级 (`EX1`→`EX2`→`EX3`) + Scoreboard | 4 级 | 4 级 |
| 目标主频 | **400 MHz** | 600 MHz | 800 MHz |
| 峰值吞吐 (Nano v2 @ 400 MHz) | **6.4 GOPS INT32 / 25.6 GOPS INT8** | — | — |
| 典型场景 | 端侧 INT8 点积、微核 | 中型推理、信号处理 | 多核张量与高吞吐并行 |

> 吞吐计算（Nano v2 @ 400 MHz）：8 lanes × 2 ops/MAC × 400 MHz = **6.4 GOPS INT32**；8 lanes × 4 INT8/lane × 2 ops/MAC × 400 MHz = **25.6 GOPS INT8**。

## 2. 指令编码格式（32-bit 定长）

每条指令采用统一的 32 位定长格式，便于零气泡译码与低功耗取指：

```text
 31   28 27  24 23  20 19  16 15                0
+-------+------+------+------+-------------------+
| opcode|  vd  |  vs1 |  vs2 |       imm16       |
+-------+------+------+------+-------------------+
  4 bit   4 bit  4 bit  4 bit       16 bit
```

| Opcode | 助记符 | 语义说明 | 延迟 / 流水 | 影响状态 |
| :---: | :--- | :--- | :---: | :--- |
| `4'h0` | `VNOP` | 空操作 | 1 cycle | `PC += 1` |
| `4'h1` | `VADD` | `vd[l] = vs1[l] + vs2[l]` | 1 cycle | `EXEC_MASK` 过滤 |
| `4'h2` | `VSUB` | `vd[l] = vs1[l] - vs2[l]` | 1 cycle | `EXEC_MASK` 过滤 |
| `4'h3` | `VAND` | `vd[l] = vs1[l] & vs2[l]` | 1 cycle | `EXEC_MASK` 过滤 |
| `4'h4` | `VOR` | `vd[l] = vs1[l] \| vs2[l]` | 1 cycle | `EXEC_MASK` 过滤 |
| `4'h5` | `VXOR` | `vd[l] = vs1[l] ^ vs2[l]` | 1 cycle | `EXEC_MASK` 过滤 |
| `4'h6` | `VMUL` | `vd[l] = (vs1[l] * vs2[l])[31:0]` | **3 cycles (EX1-EX3)** | `EXEC_MASK` + Scoreboard |
| `4'h7` | `VMAC` | `vd[l] = vd[l] + (vs1[l] * vs2[l])` | **3 cycles (EX1-EX3)** | `EXEC_MASK` + Scoreboard |
| `4'h8` | `VDOT4` | 4×有符号 INT8 点积累加到 INT32 | **3 cycles (EX1-EX3)** | `EXEC_MASK` + Scoreboard |
| `4'h9` | `VLD_SHM` | 带 Arena 边界检查的共享内存加载 | 1 cycle | 越界置 `lane_oob_mask` |
| `4'hA` | `VST_SHM` | 带 Arena 边界检查的共享内存存储 | 1 cycle | 越界屏蔽写入并锁存 OOB |
| `4'hB` | `S_SETMASK` | `exec_mask[warp] = imm16[LANES-1:0]` | 1 cycle | 标量控制更新 |
| `4'hC` | `VBARRIER` | 当前 Warp 进入栅栏，全员到达后释放 | 同步 | `warp_barrier` / `PC` |
| `4'hD` | `VHALT` | 当前 Warp 停机；全部停机且流水排空后置 `done=1` | 1 cycle | `warp_halt` / `busy` / `done` |

## 3. v2 3 级算术流水线与 Scoreboard 调度

为消除 v1 单周期 8×32×32 组合乘法/MAC 导致的 Fmax 塌陷，`FMX-G Nano v2` 将 `VMUL`、`VMAC` 与 `VDOT4` 拆分为 3 级流水线：

1. **EX1（操作数锁存与 Scoreboard 锁定）**：锁存源向量 `vec_s1`、`vec_s2`、`vec_d`、`cur_mask`、目的寄存器索引 `vrf_idx_d` 及操作码，并置位 `warp_pipe_busy[sel_warp] <= 1'b1`。
2. **EX2（乘积 / INT8×4 点积归约）**：执行 8-lane 并行 32×32 乘法或 `dot4_s8` 有符号 4×INT8 归约，结果锁存至 `ex2_prod`。
3. **EX3（累加与单端口 VRF 写回）**：对 `VMAC`/`VDOT4` 执行 `ex2_vec_d + ex2_prod` 累加（`VMUL` 直接旁路 `ex2_prod`），以最高优先级通过单写端口写入 `vrf`，累计 `perf_alu_ops` 并清除 `warp_pipe_busy[ex2_warp] <= 1'b0`。

- **RAW 冒险消除**：就绪掩码为 `warp_ready = (~warp_halt) & (~warp_barrier) & (~warp_pipe_busy)`。有在途流水算术指令的 Warp 自动等待至 EX3 写回后才发射下一条指令（包括依赖该结果的 `VADD`/`VST_SHM`、`VBARRIER` 或 `VHALT`）。
- **零气泡隐藏延迟**：4 个 Warp 轮询发射时，其他就绪 Warp 每周期持续执行，自然隐藏 3 周期算术延迟。
- **单写端口仲裁**：当 `ex2_valid` 在 EX3 写回 VRF 时，单周期写 VRF 指令（`VADD..VXOR`、`VLD_SHM`）顺延 1 周期发射，确保严格符合单写端口 1RW SRAM 约束。

## 4. 同步 1RW SRAM 存储架构（28nm 面积节省 +0.1857 mm²）

- 在 v1 中，`vrf`（2 KB = 16,384 bits）和 `shm_bank`（4 KB = 32,768 bits）位于 `if (!rst_n)` 的 `for` 循环中，综合器被迫展开为 **49,152 个异步复位触发器**。
- `FMX-G Nano v2` 彻底移除 `vrf` 与 `shm_bank` 的异步复位循环，将存储阵列独立至无 `rst_n` 的 `always @(posedge clk)` 块并添加 `(* ram_style = "block" *)` 属性，使其直接映射为 **同步 1RW SRAM / BRAM 宏单元**（保持 `imem` 同样无异步复位）。
- 在 28nm 工艺估算下，将 49,152 个异步复位 FF 替换为同步 1RW SRAM 宏可节省约 **+0.1857 mm²** 硅片面积，并显著降低复位树扇出与静态功耗。
- 软件/测试平台约束：同步 SRAM 上电后内容未定义，因此 Kernel 与 TB **不得依赖异步复位清零 VRF/SHM**，必须在启动前显式初始化输入数据与基址寄存器。

## 5. 集成 2D 跨步 Tile DMA 引擎（带 Arena 边界检查）

`FMX-G Nano v2` 内置 2D 跨步 Tile DMA 控制器（**字寻址 / word-addressed**），支持外部存储与共享内存之间的双向搬运：

| 端口 | 方向 | 位宽 | 说明 |
| :--- | :---: | :---: | :--- |
| `dma_start` | input | 1 | 启动传输脉冲（`!dma_busy` 时生效） |
| `dma_dir` | input | 1 | `0` = `ext → SHM`；`1` = `SHM → ext` |
| `dma_ext_base` | input | 32 | 外部起始字地址 |
| `dma_shm_base` | input | 16 | SHM 起始字地址 |
| `dma_line_words` | input | 8 | 每行传输的 32-bit 字数 |
| `dma_rows` | input | 8 | 传输行数（任一为 0 则立即置 `dma_done`） |
| `dma_ext_stride` | input | 16 | 外部行间跨步（word stride） |
| `dma_busy` / `dma_done` | output | 1 / 1 | 忙状态与完成锁存 |
| `dma_req_valid` / `dma_req_ready` | output / input | 1 / 1 | 主机请求握手 |
| `dma_req_we` | output | 1 | `0` = 读外部；`1` = 写外部 |
| `dma_req_addr` / `dma_req_wdata` | output | 32 / 32 | 请求字地址与写数据 |
| `dma_resp_valid` / `dma_resp_rdata` | input | 1 / 32 | 读响应有效与读数据 |

- **硬件 Arena 安全门控**：DMA 的每一次 SHM 读写均实时校验 `(dma_cur_shm_addr < arena_limit) && (dma_cur_shm_addr < SHM_WORDS)`。越界写入直接屏蔽（不污染 SHM）并锁存 `oob_sticky <= 1'b1`；越界读取返回 `32'd0` 并锁存 `oob_sticky`。

## 6. 8-Bank 交织共享内存与外部接口

共享内存 `SHM_WORDS = 1024` 按 `LANES = 8` 交织为 8 个 Bank（每 Bank 深度 128）：
- `bank_id = addr[2:0]`，`bank_row = addr[9:3]`
- `imm16[15]` (`lane_stride`)、 `imm16[14]` (`warp_stride`)、 `imm16[13:0]`（基址偏移）。

保留全部 v1 外部端口（完全向后兼容）：
- 控制/状态：`start`、`busy`、`done`、`arena_limit`、`oob_sticky`、`lane_oob_mask`
- 程序加载：`imem_wr_en`、`imem_wr_addr`、`imem_wr_data`
- 主机 SHM 端口：`shm_ext_wr_en`、`shm_ext_rd_en`、`shm_ext_addr`、`shm_ext_wdata`、`shm_ext_rdata`
- 性能计数器：`perf_cycles`、`perf_alu_ops`

## 7. 自检测试基准（`tb/tb_fmx_g_nano.v`）

1. 显式初始化同步 SHM/VRF（不依赖异步复位清零存储阵列）；
2. 4-Warp 并发执行 3 级流水线 `VMUL` / `VMAC` / `VDOT4` 逐位精确校验；
3. RAW 冒险 Scoreboard 停顿验证（`VMUL → VADD → VST_SHM`、`VMAC → VST_SHM`、`VDOT4 → VST_SHM`）；
4. `EXEC_MASK = 8'h0F` 谓词发散校验；
5. 2D 跨步 Tile DMA 双向传输（`ext → SHM` 与 `SHM → ext`）及 `arena_limit` 越界写保护校验；
6. 全部通过时输出 `PASS: tb_fmx_g_nano`。
