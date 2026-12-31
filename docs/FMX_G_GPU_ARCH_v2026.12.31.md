# FMX-G GPU 计算单元架构手册 (`v2026.12.31`)

`FMX-G` 是面向边缘 AI 与通用并行计算的可综合 Verilog-2005 **Compute-First SIMT/SIMD GPU** 架构家族。首个参考实现 `FMX-G Nano`（`rtl/fmx_g_nano.v`）采用非乱序（non-OoO）、吞吐优先的设计理念，以极低面积开销提供多 Warp 并发调度、8-lane 锁步 VALU、8-bank 交织共享内存（Scratchpad）以及硬件级 Arena 越界防护。

## 1. 家族扩展谱系（Nano / Pro / Ultra）

| 规格参数 | `FMX-G Nano`（当前 RTL） | `FMX-G Pro`（规划） | `FMX-G Ultra`（规划） |
| :--- | :---: | :---: | :---: |
| 计算单元 (CU) 数 | 1 | 4 | 16 |
| 每 CU `LANES` | 8 | 16 | 32 |
| 每 CU `NUM_WARPS` | 4 | 8 | 16 |
| 共享内存 `SHM_WORDS` | 1024 (4 KB) | 4096 (16 KB) | 16384 (64 KB) |
| Bank 数量 | 8（与 `LANES` 对齐） | 16 | 32 |
| 向量寄存器堆 | 16 × 32b/lane/warp | 32 × 32b/lane/warp | 32 × 32b/lane/warp |
| 典型场景 | 端侧 INT8 点积、微核 | 中型推理、信号处理 | 多核张量与高吞吐并行 |

## 2. 指令编码格式（32-bit 定长）

每条指令采用统一的 32 位定长格式，便于零气泡译码与低功耗取指：

```text
 31   28 27  24 23  20 19  16 15                0
+-------+------+------+------+-------------------+
| opcode|  vd  |  vs1 |  vs2 |       imm16       |
+-------+------+------+------+-------------------+
  4 bit   4 bit  4 bit  4 bit       16 bit
```

| Opcode | 助记符 | 语义说明 | 影响状态 |
| :---: | :--- | :--- | :--- |
| `4'h0` | `VNOP` | 空操作 | `PC += 1` |
| `4'h1` | `VADD` | `vd[l] = vs1[l] + vs2[l]` | `EXEC_MASK` 过滤 |
| `4'h2` | `VSUB` | `vd[l] = vs1[l] - vs2[l]` | `EXEC_MASK` 过滤 |
| `4'h3` | `VAND` | `vd[l] = vs1[l] & vs2[l]` | `EXEC_MASK` 过滤 |
| `4'h4` | `VOR` | `vd[l] = vs1[l] \| vs2[l]` | `EXEC_MASK` 过滤 |
| `4'h5` | `VXOR` | `vd[l] = vs1[l] ^ vs2[l]` | `EXEC_MASK` 过滤 |
| `4'h6` | `VMUL` | `vd[l] = (vs1[l] * vs2[l])[31:0]` | `EXEC_MASK` 过滤 |
| `4'h7` | `VMAC` | `vd[l] = vd[l] + (vs1[l] * vs2[l])` | `EXEC_MASK` 过滤 |
| `4'h8` | `VDOT4` | 4×有符号 INT8 点积累加到 INT32 | `EXEC_MASK` 过滤 |
| `4'h9` | `VLD_SHM` | 带 Arena 边界检查的共享内存加载 | 越界置 `lane_oob_mask` |
| `4'hA` | `VST_SHM` | 带 Arena 边界检查的共享内存存储 | 越界屏蔽写入并锁存 OOB |
| `4'hB` | `S_SETMASK` | `exec_mask[warp] = imm16[LANES-1:0]` | 标量控制更新 |
| `4'hC` | `VBARRIER` | 当前 Warp 进入栅栏，全员到达后释放 | `warp_barrier` / `PC` |
| `4'hD` | `VHALT` | 当前 Warp 停机；全部停机后置 `done=1` | `warp_halt` / `busy` / `done` |

### `VDOT4` 数据通路（Edge AI 核心指令）

对每个活跃 Lane `l`，将 `vs1[l]` 和 `vs2[l]` 视为 4 个紧凑排列的有符号 INT8（`[7:0]`, `[15:8]`, `[23:16]`, `[31:24]`），先分别符号扩展为 16 位乘积再扩展至 32 位求和并累加至 `vd[l]`，单周期完成 8 lane × 4 MAC = 32 次 INT8 MAC。

## 3. Warp 调度与 `EXEC_MASK` 分支发散模型

- **4-Warp 轮询调度器 + Scoreboard**：维护每 Warp 的 `warp_pc`、`warp_exec_mask`、`warp_halt` 与 `warp_barrier`。每周期就绪掩码为 `warp_ready = (~warp_halt) & (~warp_barrier)`，轮询指针 `rr_ptr` 公平选择下一个可执行 Warp。
- **零重收敛栈谓词发散**：`FMX-G Nano` 不实现复杂的硬件 SIMT 重收敛栈，而是由编译器/Kernel 显式通过 `S_SETMASK` 更新 `EXEC_MASK[LANES-1:0]`。被屏蔽的 Lane（`EXEC_MASK[l] == 0`）在 VALU 与访存指令中均保持原寄存器/内存值不变。
- **`VBARRIER` 同步**：当所有未停机 Warp 均到达 `VBARRIER`（`(next_barrier | warp_halt) == {NUM_WARPS{1'b1}}`）时，硬件一次性清除栅栏标志并同步推进所有等待 Warp 的 PC。

## 4. 8-Bank 交织共享内存（Scratchpad）

共享内存总容量 `SHM_WORDS = 1024`，按 `LANES = 8` 交织划分为 8 个独立 Bank（每 Bank 深度 `BANK_DEPTH = SHM_WORDS / LANES = 128`）：

- `bank_id  = addr[2:0]`（即 `addr % LANES`）
- `bank_row = addr[9:3]`（即 `addr / LANES`）

`VLD_SHM` / `VST_SHM` 在 `imm16` 中内置访存模式位：
- `imm16[15]` (`lane_stride`)：置 `1` 时自动加 lane 索引 `l`，使 8 条通道在同一周期无冲突访问 8 个不同 Bank。
- `imm16[14]` (`warp_stride`)：置 `1` 时自动加 `sel_warp * LANES`，使同一份 Kernel 代码下的 4 个 Warp 自动隔离各自的数据切片。
- `imm16[13:0]`：无符号基址偏移；当 `imm16[15:14] == 2'b00` 时退化为每 Lane 独立间接寻址（Gather/Scatter）。

## 5. 硬件 Arena 边界安全

外部控制口提供 `arena_limit` CSR 输入。每次执行 `VLD_SHM` 或 `VST_SHM` 时，硬件对所有活跃 Lane 并行检查：

```text
in_bounds[l] = (lane_addr < arena_limit) && (lane_addr < SHM_WORDS)
```

- **读取越界 (`VLD_SHM`)**：返回 `32'd0`，并将 `oob_sticky <= 1'b1`、`lane_oob_mask[l] <= 1'b1`。
- **写入越界 (`VST_SHM`)**：直接屏蔽该 Lane 的 Bank 写使能，确保越界地址处的内存内容**绝不被篡改**，同时锁存 `oob_sticky` 与 `lane_oob_mask`。

## 6. 外部 MMIO / DMA 接口

- 控制与状态：`start`、`busy`、`done`、`arena_limit`、`oob_sticky`、`lane_oob_mask`
- 程序加载：`imem_wr_en`、`imem_wr_addr`、`imem_wr_data`
- 主机共享内存 DMA：`shm_ext_wr_en`、`shm_ext_rd_en`、`shm_ext_addr`、`shm_ext_wdata`、`shm_ext_rdata`
- 性能计数器：`perf_cycles`（运行总周期数）、`perf_alu_ops`（有效活跃 Lane ALU 操作累计次数）

## 7. 从 Fermix `Simd[T, N]` 到 `FMX-G` 的映射

| Fermix 语言抽象 | `FMX-G Nano` 硬件映射 |
| :--- | :--- |
| `Simd[i32, 8]` | 单 Warp 内 1 个向量寄存器 `v0..v15`（8 × 32b） |
| `Simd[i8, 32]`（紧凑 4-pack） | 8 Lane × 4 个打包 INT8，直接映射 `VDOT4` |
| `a + b` / `a * b` | `VADD` / `VMUL` |
| `fma(a, b, acc)` | `VMAC` |
| `dot4_acc(a, b, acc)` | `VDOT4` |
| `using(arena)` 切片访问 | `VLD_SHM` / `VST_SHM` + `arena_limit` 硬件边界门控 |
| 条件谓词掩码 `select` / `where` | `S_SETMASK` 更新 `EXEC_MASK[7:0]` |
| Warp 协同屏障 | `VBARRIER` |

## 8. 自检测试基准

配套测试平台 `tb/tb_fmx_g_nano.v`（兼容 Verilator 与 Icarus Verilog）在单份多 Warp Kernel 中完成以下验证：
1. 4-Warp 轮询并发执行与 `VBARRIER` 同步；
2. 8-wide SIMD `VADD`、`VMAC` 与有符号 `VDOT4`（INT8×4→INT32）逐位精确校验；
3. `EXEC_MASK = 8'h0F` 谓词发散校验（被屏蔽通道保留 `0xCAFE_0000 + idx` 哨兵值）；
4. 8-Bank 交织共享内存连续读写；
5. Arena 越界写入防护（Lane 7 写入地址 `300 >= arena_limit=256` 被屏蔽，`lane_oob_mask == 8'h80`，且地址 `300` 的 `0xDEAD_BEEF` 哨兵保持完整）。
