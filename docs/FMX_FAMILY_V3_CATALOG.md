# FMX-DF Scheme-A 芯片家族架构目录（v3 / `r2027.01`）

**文档版本**: `r2027.01`（CalVer 发布标签，对齐 Scheme-A 统一命名体系）
**适用仓库**: `androidpoeple-research-bot/fmx-df-silicon`
**互连底座**: 64-bit 能力令牌交叉开关 `Cap-NoC`（`rtl/fmx_cap_noc.v`）
**存储架构**: 分片混合 6T SRAM 宏（`rtl/fmx_sram_macros.v`）+ 8-bit OPI PSRAM / QSPI Flash（`rtl/fmx_opi_qspi_mem.v`）

---

## 1. SKU 命名规范（Scheme-A）

全家族采用四段式硬件 SKU 编码，并辅以 CalVer 版本后缀：

```text
FMX-<Class><ExecClass><IssueWidth><Rev>  [rYYYY.MM]
```

| 字段 | 含义 | 取值定义 |
| --- | --- | --- |
| `<Class>` | 引擎大类 | `C` = 通用/实时控制 CPU；`N` = 神经网络/张量加速；`G` = 图形/GPGPU；`B` = 无线基带调制解调；`M` = ISP 与视频/媒体变换；`X` = 异构整合 SoC |
| `<ExecClass>` | 执行微架构级别 | `1` = 超精简顺序微核；`2` = 实时 DSP/流式阵列；`3` = 增强型中端核；`5` = 旗舰多发射/全功能 SoC |
| `<IssueWidth>` | 发射宽度或通道规模编码 | CPU 为典型发射宽度（`1`/`2`）；加速器为阵列/槽位规模标识（如 `00` 标准、`16` 16-lane/slot、`04` 4-domain 异构） |
| `<Rev>` | 硅片/RTL 修订号 | `0` = 基线首版；后续递增（与 `rYYYY.MM` 日历版本协同） |
| `rYYYY.MM` | CalVer 发布版本 | 当前家族目录基准：**`r2027.01`** |

---

## 2. 完整家族 SKU 总览

> 说明：标记为「已实现 RTL」的模块直接对应本仓库源码路径；标记为「家族规划」的条目代表 Scheme-A 目录中的演进规格，避免将规划指标混同于已完成 OpenROAD 签核数据。

| SKU | 类别 / 角色 | 仓库状态 | 主 RTL 模块路径 | 关键微架构特征 | 关联测试 / 文档 |
| --- | --- | --- | --- | --- | --- |
| **`FMX-C110`** | 超低功耗常开安全 / PMU MCU | 已实现 RTL | `rtl/fmx_df_family.v`（`fmx_nano`） / `rtl/v2/fmx_nano_top.v` | 8-slot 发射窗、Early AGU、NVIC-lite、硬件 Arena 越界陷落；Nangate45 基准 549.4 MHz / 17.07 mW（v1） | `tb/tb_fmx_nano_v2.v`、`tb/tb_fmx_c110_runner.v` |
| **`FMX-C210`** | 高效实时控制 / 边缘 DSP 核 | 已实现 RTL | `rtl/fmx_df_family.v`（`fmx_pro`） / `rtl/v2/fmx_pro_top.v` | 在 C110 基础上集成 8-bit 部分积 4 周期 MUL/MAC、32 周期 DIV、4 周期 FP32 FPU（`fmx_v2_dsp_fpu.v`）；Nangate45 基准 558.2 MHz / 23.42 mW（v1） | `tb/tb_fmx_pro_v2.v` |
| **`FMX-C320`** | 中端双发射应用 / 数据流核 | 家族规划 | 预留：`rtl/v2/` | 面向 2-wide 顺序/浅乱序控制流与扩展 Zcmp/RVC 压缩指令（`fmx_v2_rvc_dec.v`、`fmx_v2_zcmp_fsm.v`） | 对齐 `docs/FMX_CPU_V2_ISA_SPEC_v2026.12.31.md` |
| **`FMX-C520`** | 旗舰主控 / 流式计算 CPU | 已实现 RTL | `rtl/fmx_df_family.v`（`fmx_ultra`） / `rtl/v2/fmx_ultra_top.v` | 16-slot 发射窗、64B 突发 L1 + 预取、异步 DMA Ping-Pong、16 项 BHT、4 项 MSHR（`fmx_mshr_4entry.v`）；Nangate45 基准 606.8 MHz / 78.15 mW（v1） | `tb/tb_fmx_ultra_v2.v`、`tb/tb_ultra_mem_subsys.v` |
| **`FMX-N100`** | 轻量级 NPU / INT8 张量引擎 | 家族规划 | 预留：`rtl/v2/` | 面向片上 256 KB 分块（Tiling）的低功耗 INT8/INT4 脉动阵列，受 OPI PSRAM 带宽屋顶（88.9 OP/B）约束设计 | 对齐 `docs/FMX_SOC_FLOORPLAN_v2026.12.31.md` |
| **`FMX-G216`** | 轻量级图形 / GPGPU 引擎 | 已实现 RTL | `rtl/fmx_g_nano.v` | Tile 驱动渲染与计算管线，配套 64 KB Tile SRAM 与异步 DMA 队列 + Fence 栅栏同步 | `tb/tb_fmx_g_nano.v`、`docs/FMX_G_GPU_ARCH_v2026.12.31.md` |
| **`FMX-B200`** | 独立域无线基带 Modem 引擎 | 已实现 RTL | `rtl/fmx_bb_modem.v` | 独立 `PD_BB` / `clk_rf_iq` 时钟域、Gray-FIFO 跨时钟域桥接、OFDM/FEC 帧缓冲与隔离 DMA 主端口 | `tb/tb_fmx_bb_modem.v`、`docs/FMX_BB_BASEBAND_v2026.12.31.md` |
| **`FMX-M100`** | **ISP 与视频/媒体变换引擎** | **已实现 RTL（本分支）** | **`rtl/v2/fmx_m100_isp_media.v`** | **3 模式硬件数据通路**：(0) BT.601 定点 `RGB888→YUV444`；(1) 可编程 3×3 有符号 `Conv/Sobel`（8×8 零填充输出，内 6×6 有效）；(2) H.264/AVC 精确 4×4 整数前向 DCT 蝶形变换（零浮点）；原子 `epoch[15:0]`/`cap_id[3:0]` 快照 DMA | `tb/tb_fmx_m100_isp_media.v` |
| **`FMX-X504`** | 四域异构整合 SoC 顶层 | 已实现 RTL | `rtl/fmx_soc_v2_top.v` / `rtl/fmx_hetero_soc_top.v` | 集成 `Cap-NoC` 64-bit 互连、主控 CPU、常开 MCU、GPU 与基带等异构域，配套 `fmx_opi_qspi_mem.v` 与 CMO/DMA Fence 一致性单元 | `tb/tb_fmx_soc_v2.v`、`tb/tb_fmx_hetero_soc.v` |

---

## 3. `FMX-M100` ISP 与视频/媒体变换引擎详述

`FMX-M100`（模块名：`fmx_m100_isp_media`，`VERSION = 32'h4D31_0001`）采用纯可综合 Verilog-2005 编写，包含 32-bit MMIO 从接口与 64-bit Cap-NoC 主接口。

### 3.1 三种硬件工作模式（`CTRL[2:1]`）

1. **Mode 0 — `RGB888 → YUV444`（BT.601 整数近似）**
   - `Y = (( 66*R + 129*G +  25*B + 128) >> 8) + 16`
   - `U = ((-38*R -  74*G + 112*B + 128) >> 8) + 128`
   - `V = ((112*R -  94*G -  18*B + 128) >> 8) + 128`
   - 使用 24-bit 有符号中间精度与算术右移（`>>> 8`），输出钳位至 `[0, 255]`。
   - 输入/输出缓冲：单次支持 `1..16` 像素（每字 1 像素 `{8'h00, B, G, R}` → `{8'h00, V, U, Y}`）。

2. **Mode 1 — `3×3` 2D 卷积 / Sobel 滤波（8×8 灰度瓦片）**
   - 9 个可编程 8-bit 有符号卷积核系数 `k00..k22`（`REG_CONV_K0/K1/K2`）。
   - 支持可选绝对值幅值（`CTRL[5] = CONV_ABS_EN`）、算术右移（`CTRL[11:8] = CONV_SHIFT`）、有符号 16-bit 偏置（`REG_CONV_BIAS`）与 `[0, 255]` 饱和钳位。
   - **边界策略**：输出为 **零填充 8×8 瓦片**（边框像素固定输出 `8'd0`，内部 6×6 坐标 `row/col ∈ [1..6]` 为有效卷积结果）。

3. **Mode 2 — `4×4` H.264/AVC 整数前向 DCT 蝶形变换**
   - 精确执行 `Y = C * X * C^T`（零浮点、零乘法器、纯移位加减蝶形）：
     ```text
     C = [[ 1,  1,  1,  1],
          [ 2,  1, -1, -2],
          [ 1, -1, -1,  1],
          [ 1, -2,  2, -1]]
     ```
   - 两阶段流水计算：Pass 1（4 个周期行变换至 `dct_tmp[0:15]`）→ Pass 2（4 个周期列变换至 `out_buf[0:7]`）。
   - 内部中间精度为 24-bit 有符号整数，输出饱和截断为 16-bit 有符号系数（每 32-bit 字打包 2 个系数）。

### 3.2 原子 Capability 安全契约

- 在 `ST_IDLE` 收到 `CTRL.START = 1` 脉冲的同一时钟沿，硬件立即快照锁定 `cap_id_lat_q <= cfg_cap_id_q` 与 `cap_epoch_lat_q <= cfg_cap_epoch_q`（以及 `mode`、`dma_en`、`src_off`、`dst_off`、`pixel_cnt`）。
- 整个 DMA 读写突发期间，即使软件中途篡改 `REG_CAP_CFG`，所有发往 Cap-NoC 的 `noc_req_cap_id` 与 `noc_req_cap_epoch` 仍严格保持快照值，避免混用代际标签。
- 若任意 Cap-NoC 响应返回 `noc_resp_status != 3'd0`，立即置位 `STATUS.ERR`、`IRQ_STAT.ERR_IRQ` 并锁存错误码 `LAST_NOC_STATUS`，随后安全收敛至 `ST_DONE`。

### 3.3 MMIO 寄存器映射（`0x00..0xBC`）

| 偏移 | 名称 | 属性 | 说明 |
| --- | --- | :---: | --- |
| `0x00` | `CTRL` | RW | `[0]` START（W1P），`[2:1]` MODE，`[3]` SOFT_RST（W1P），`[4]` DMA_EN，`[5]` CONV_ABS_EN，`[11:8]` CONV_SHIFT |
| `0x04` | `STATUS` | RO | `[0]` BUSY，`[1]` DONE，`[2]` ERR，`[5:3]` LAST_NOC_STATUS，`[7:6]` CUR_MODE，`[11:8]` ACTIVE_CAP_ID，`[27:12]` ACTIVE_EPOCH |
| `0x08` | `SRC_OFFSET` | RW | 源数据 Cap-NoC 相对偏移地址 |
| `0x0C` | `DST_OFFSET` | RW | 目标数据 Cap-NoC 相对偏移地址 |
| `0x10` | `CAP_CFG` | RW | `[3:0]` CAP_ID，`[31:16]` CAP_EPOCH |
| `0x14` | `PIXEL_CNT` | RW | Mode 0 像素数（硬件钳位 `1..16`） |
| `0x18..0x20` | `CONV_K0..K2` | RW | 3×3 有符号 8-bit 卷积核系数（每寄存器 3 个系数） |
| `0x24` | `CONV_BIAS` | RW | Mode 1 有符号 16-bit 输出偏置 |
| `0x28` | `IRQ_STAT` | W1C | `[0]` DONE_IRQ，`[1]` ERR_IRQ |
| `0x2C` | `VERSION` | RO | 固定版本标识 `32'h4D31_0001` |
| `0x30` | `PERF_CYC` | RO | 最近一次操作活跃周期计数 |
| `0x34` | `DMA_WR_CNT` | RO | 最近一次操作完成的 64-bit DMA 写 beat 数 |
| `0x40..0x7C` | `IN_BUF[0..15]` | RW | 64B 本地输入瓦片缓冲 |
| `0x80..0xBC` | `OUT_BUF[0..15]` | RO | 64B 本地输出瓦片缓冲 |

---

## 4. Cap-NoC 与 SRAM 集成映射

### 4.1 64-bit Cap-NoC 主/从域映射（`rtl/fmx_cap_noc.v`）

`fmx_cap_noc` 当前实现为 **5-Master × 4-Slave 64-bit 流水线能力令牌交叉开关**（16 项 CRF，复位 `epoch = 1`）：

| 端口 | 角色 | 典型连接引擎 / 地址窗口 | 适配器 |
| --- | --- | --- | --- |
| `M0` | Host CPU 主口 | `FMX-C520`（Ultra） | `fmx_noc_m64_adapter` |
| `M1` | Realtime / DSP 主口 | `FMX-C210`（Pro） | `fmx_noc_m64_adapter` |
| `M2` | 图形 DMA 主口 | `FMX-G216`（GPU） / 媒体复用或扩展 `M5` 接入 `FMX-M100` | `fmx_noc_m32_to_64_adapter`（M100 为原生 64-bit） |
| `M3` | 常开安全 / PMU 主口 | `FMX-C110`（Nano） | `fmx_noc_m32_to_64_adapter` |
| `M4` | 隔离基带 DMA 主口 | `FMX-B200`（BB Modem） | `fmx_noc_m32_to_64_adapter` |
| `S0` | 片上共享 SRAM | `0x0000_0000 .. 0x000F_FFFF`（256 KB 窗口） | 原生 64-bit |
| `S1` | 片外存储窗口 | `0x1000_0000 .. 0x3FFF_FFFF`（OPI PSRAM `0x1xxx` / QSPI XIP `0x2xxx`） | `fmx_noc_s64_to_32_adapter` |
| `S2` | 外设与系统 CSR | `0x4000_0000 .. 0x400F_FFFF` | `fmx_noc_s64_to_32_adapter` |
| `S3` | 加速器 MMIO 窗口 | `0x5000_0000 .. 0x500F_FFFF`（GPU `0x5000_0000`、BB `0x5008_0000`、预留 M100 媒体 MMIO 子窗） | `fmx_noc_s64_to_32_adapter` |

### 4.2 28nm 碎裂化 SRAM 宏与版图预算对照

依据 `docs/FMX_SOC_FLOORPLAN_v2026.12.31.md`（诚实 28nm 预算，总计 **256 KB SRAM = 0.654 mm²**，有效密度 **391.4 KB/mm²**）及 `rtl/fmx_sram_macros.v` 标准封装：

| SRAM 宏 / 区域 | 容量 | 28nm 面积 (mm²) | 密度 (KB/mm²) | 所属电源岛 / 时钟域 | 典型复用对象 |
| --- | ---: | ---: | ---: | --- | --- |
| `SRAM L1/BHT` | 32 KB | 0.114 | 280.7 | `PD_CPU` / `clk_cpu` | `FMX-C520` 指令/数据缓冲与 BHT |
| `SRAM GPU Tile` | 64 KB | 0.160 | 400.0 | `PD_GPU` / `clk_gpu` | `FMX-G216` 瓦片渲染与计算复用 |
| `SRAM L2 Bank 0` | 64 KB | 0.130 | 492.3 | `SYS` / `clk_noc` | 共享帧缓冲 / `FMX-M100` 瓦片乒乓 |
| `SRAM L2 Bank 1` | 64 KB | 0.130 | 492.3 | `SYS` / `clk_noc` | 共享帧缓冲 / `FMX-M100` 瓦片乒乓 |
| `SRAM BB/FIFO` | 32 KB | 0.120 | 266.7 | `SYS` / `clk_noc` | `FMX-B200` Gray-FIFO 与协议缓冲 |
| **合计** | **256 KB** | **0.654** | **391.4** | — | — |

标准 6T SRAM 宏封装原语（`rtl/fmx_sram_macros.v`，支持 `USE_HARD_SRAM_MACRO` 切换 FakeRAM45 / OpenROAD 黑盒）：
- `fmx_sram_1rw_4096x32`：16 KB 单口数据宏（1 周期同步读写，字节写掩码）
- `fmx_sram_1rw_2048x32`：8 KB 单口 Bank 宏（双 Bank Ping-Pong Scratchpad）
- `fmx_sram_1rw_512x24`：Tag + Valid + Meta 缓存标签宏

---

## 5. 验证与签核命令参考

```bash
# 云端 EDA 全量仿真与综合矩阵
gh workflow run eda-sim.yml -R androidpoeple-research-bot/fmx-df-silicon

# 本地（需安装 iverilog / verilator）FMX-M100 自检
iverilog -g2005 -Wall -o /tmp/tb_m100 rtl/v2/fmx_m100_isp_media.v tb/tb_fmx_m100_isp_media.v
vvp /tmp/tb_m100
verilator --lint-only -Wall --language 1364-2005 rtl/v2/fmx_m100_isp_media.v
```
