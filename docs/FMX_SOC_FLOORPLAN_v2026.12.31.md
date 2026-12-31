# FMX 异构 SoC 全芯片架构与 28nm/45nm 版图排布手册

**版本**: `v2026.12.31`
**对应分支**: `feat/fmx-full-soc-floorplan`
**RTL 顶层**: `rtl/fmx_hetero_soc_top.v`（100% 独立编译，不强依赖外部 GPU/Baseband 分支）
**版图图谱**: `docs/fmx_soc_floorplan_28nm.svg`（由 `scripts/gen_soc_floorplan.py` 自动生成并校验零重叠）

---

## 1. 全芯片架构总览

FMX 异构移动/边缘 SoC 采用统一 Fermix-DF 指令集与硬件 Arena 边界检查契约，通过 **4×4 非阻塞片上总线交叉开关（NoC Crossbar）** 将主控 CPU 集群、实时 DSP、GPU DMA、常开安全/PMU 核以及共享 L2/Scratchpad、外部 LPDDR4、系统外设和扩展加速器连接为一体：

- **M0 — `FMX-Ultra` 主控 CPU**（16-slot 发射窗、64B Burst L1、异步 DMA、16 项 2-bit BHT）
- **M1 — `FMX-Pro` 实时/基带 DSP**（8-slot、4 周期 MUL/MAC、32 周期非阻塞 DIV、4 周期 FP32 FPU）
- **M2 — `FMX-G` GPU DMA 扩展口**（通过 `gpu_dma_*` 端口接入，支持独立分支联调）
- **M3 — `FMX-Nano` 常开安全/PMU 核**（8-slot、低功耗控制与防火墙策略管理）
- **S0 — 共享双体 Scratchpad / L2**（`fmx_dual_bank_spad` 16 KB 无冲突乒乓 SRAM）
- **S1 — 外部 LPDDR4/DDR 桥接口**（`ddr_*` 扩展口）
- **S2 — 系统外设子系统**（AXI4-Lite 桥接 `fmx_uart_lite` 与 `fmx_timer_lite`）
- **S3 — GPU 与基带 MMIO 控制口**（`gpu_mmio_*` 与 `bb_mmio_*`）
- **调试与精确异常**: `fmx_debug_tap`（2 硬件断点 + 单步 + 抽象 CSR 口）直连 `fmx_precise_exc`（RISC-V 风格 `mstatus`/`mtvec`/`mepc`/`mcause`/`mtval`/`mcycle`/`minstret`）。

---

## 2. 时钟域与复位架构

| 时钟域 | 典型频率 (28nm) | 驱动模块 | 跨时钟域 (CDC) 策略 |
| --- | --- | --- | --- |
| `clk_aon` | 32 kHz / 26 MHz | `PD_AON` (`FMX-Nano`、PMU、Timer) | 双触发器同步器 + 异步复位同步释放 |
| `clk_cpu` | 800 MHz – 1.2 GHz | `PD_CPU` (`FMX-Ultra`、`FMX-Pro`、L1$) | 异步 FIFO / 握手桥接入 NoC |
| `clk_gpu` | 600 MHz – 900 MHz | `PD_GPU` (`FMX-G Pro` 2-CU、Tile SRAM) | 异步 DMA 队列接入 NoC M2 |
| `clk_bb` | 400 MHz – 600 MHz | `PD_BB` (`FMX-BB` OFDM/FEC) | 边沿同步中断 `bb_irq` + MMIO 桥 |
| `clk_noc` | 500 MHz – 800 MHz | `4x4 NoC Crossbar`、共享 L2、SPAD | 主系统同步互连域 |
| `clk_ddr` | LPDDR4-3200 | `LPDDR4 PHY` + 控制器 | PHY 硬宏内部 DDR 时钟域 |

复位策略：全芯片支持低有效异步复位 `rst_n`，各电源岛在退出掉电状态时经由 `PD_AON` 的 PMU 序列器执行 **隔离钳位（Isolation）→ 上电 → 复位释放 → 解除隔离**。

---

## 3. 四个电源域 (Power Islands) 与 DVFS 策略

| 电源岛 | 包含宏单元 | 默认供电策略 | DVFS 档位 |
| --- | --- | --- | --- |
| `PD_AON` | `FMX-Nano`、AON PMU/PLL、UART/Timer/JTAG/ROM | **常开**（Always-On），负责唤醒、安全监控与防火墙配置 | 0.75 V 固定低漏电 |
| `PD_CPU` | `FMX-Ultra`、`FMX-Pro`、CPU L1$ | 支持独立电源门控与动态调频调压 | 0.80 V / 0.90 V / 1.00 V |
| `PD_GPU` | `FMX-G Pro` (2-CU)、64 KB GPU SRAM | 按渲染任务按需上电，空闲快速掉电 | 0.75 V / 0.85 V / 0.95 V |
| `PD_BB` | `FMX-BB` OFDM/FEC 基带调制解调器 | 随无线帧/睡眠周期动态门控 | 0.80 V / 0.90 V |

---

## 4. 4×4 NoC Crossbar 地址映射表

| 从设备 | 地址范围 | 大小 | 功能描述 |
| --- | --- | --- | --- |
| **S0** | `0x0000_0000 .. 0x000F_FFFF` | 1 MB | 共享 L2 / 双体 Scratchpad（16 KB 实体映射到低地址） |
| **S1** | `0x1000_0000 .. 0x3FFF_FFFF` | 768 MB | 外部 LPDDR4 / DDR 内存桥接空间 |
| **S2** | `0x4000_0000 .. 0x400F_FFFF` | 1 MB | 系统外设 / 安全与 PMU CSR（`0x4000_00xx`: UART；`0x4000_01xx`: Timer） |
| **S3** | `0x5000_0000 .. 0x500F_FFFF` | 1 MB | GPU MMIO (`0x5000_0000..0x5007_FFFF`) & Baseband MMIO (`0x5008_0000..0x500F_FFFF`) |

仲裁机制：每个从设备配备独立的 2-bit 轮询指针（`rr_ptr_s0..s3`），不同从设备之间实现 **完全非阻塞并发传输**，同一从设备争用时保证严格公平。

---

## 5. 安全防火墙矩阵 (Arena / Domain Firewall)

`fmx_noc_crossbar` 在每个主设备入口处执行两级权限检查：
1. **区域访问掩码 `m*_fw_allow[3:0]`**：控制主设备对 S0–S3 的基础读/写可见性。
2. **受保护写拦截 `fw_wr_prot[3:0]` + `fw_trusted_mask[3:0]`**：若目标从设备开启写保护且主设备不在受信任掩码中，则所有写事务在进入从设备之前被硬件直接阻断。

默认策略（与 `tb/tb_fmx_hetero_soc.v` 一致）：

| 主设备 | `fw_allow` | 是否受信任 | S0 (L2/SPAD) | S1 (LPDDR4) | S2 (外设/PMU) | S3 (加速器 MMIO) |
| --- | --- | --- | --- | --- | --- | --- |
| **M0: `FMX-Ultra`** | `4'b1111` | ✅ | R/W | R/W | R/W | R/W |
| **M1: `FMX-Pro`** | `4'b1011` | ❌ | R/W | R/W | 禁止 | R/W |
| **M2: `FMX-G` GPU DMA** | `4'b0011` | ❌ | R/W | R/W | **拦截 (写保护+禁访)** | 禁止 |
| **M3: `FMX-Nano`** | `4'b1111` | ✅ | R/W | R/W | R/W | R/W |

违规处理：被拦截事务**不会驱动任何目标从设备 `req_valid`**，立即返回 `resp_err = 1'b1`（`rdata = 32'hDEAD_FA11`）防止总线死锁，同时锁存粘性信号 `firewall_fault`、`fault_master_id`、`fault_slave_id`、`fault_addr`、`fault_is_write` 并累加 `fault_cnt`。

---

## 6. 45nm 实测签核基准 vs 28nm 面积/功耗预算

基准数据来自 OpenROAD Nangate45 物理签核：`fmx_nano`（`0.0952 mm²` / `17.07 mW`）、`fmx_pro`（`0.1460 mm²` / `23.42 mW`）、`fmx_ultra`（`0.2330 mm²` / `78.15 mW`）。
28nm 缩放系数：**面积 ≈ `0.42×`**，**动态功耗 ≈ `0.55×`**。

| 宏单元 | 电源岛 | 45nm 面积 (mm²) | 45nm 功耗 (mW) | 28nm 面积 (mm²) | 28nm 功耗 (mW) | 数据来源 |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| `FMX-Ultra` | `PD_CPU` | 0.2330 | 78.15 | 0.0979 | 42.98 | OpenROAD Nangate45 实测签核 |
| `FMX-Pro` | `PD_CPU` | 0.1460 | 23.42 | 0.0613 | 12.88 | OpenROAD Nangate45 实测签核 |
| `CPU L1$` (32KB) | `PD_CPU` | 0.1100 | 18.00 | 0.0462 | 9.90 | 28nm 6T SRAM 估算 |
| `FMX-G Pro` (2-CU) | `PD_GPU` | 0.5400 | 165.00 | 0.2268 | 90.75 | 2-CU 缩放估算 |
| `GPU SRAM` (64KB) | `PD_GPU` | 0.2400 | 34.00 | 0.1008 | 18.70 | 28nm 6T SRAM 估算 |
| `Shared L2 + SPAD` (256KB+16KB) | `SYS` | 0.6200 | 68.00 | 0.2604 | 37.40 | 28nm 6T SRAM 估算 |
| `4x4 NoC Xbar` + Firewall | `SYS` | 0.1800 | 32.00 | 0.0756 | 17.60 | RTL 综合估算 |
| `FMX-BB Modem` (OFDM/FEC) | `PD_BB` | 0.3900 | 92.00 | 0.1638 | 50.60 | 基带缩放估算 |
| `FMX-Nano` | `PD_AON` | 0.0952 | 17.07 | 0.0400 | 9.39 | OpenROAD Nangate45 实测签核 |
| `AON PMU / PLL` | `PD_AON` | 0.2200 | 14.00 | 0.0924 | 7.70 | 模拟/电源管理估算 |
| `Sys Periph` (UART/Tmr/JTAG/ROM) | `PD_AON` | 0.1300 | 9.50 | 0.0546 | 5.23 | RTL 综合估算 |
| `LPDDR4 PHY + Ctrl` | `PHY` | 0.6800 | 145.00 | 0.2856 | 79.75 | 28nm PHY 估算 |
| **合计（宏单元总计）** | — | **3.5842** | **696.14** | **1.5054** | **382.88** | 自动汇总校验 |

- **28nm 裸片外框（Die Outline）**: `2.60 mm × 2.00 mm = 5.20 mm²`（含 `0.14 mm` 四周 I/O Pad Ring）。
- **核心逻辑区域（Core Region）**: `2.32 mm × 1.72 mm = 3.99 mm²`，宏单元净面积占比约 `37.7%`，为顶层时钟树、全局电源网格（PDN）、布线通道及电源岛隔离带留足物理余量。

---

## 7. 28nm 版图排布策略与物理实现注意事项

1. **互连缩短与拥塞缓解**：`4x4 NoC Crossbar` 与 `Shared L2 + SPAD` 置于芯片几何中心（`SYS` 区域），上方紧邻 `PD_CPU` 与 `PD_GPU`，右侧紧邻 `PD_BB`，下方直通 `LPDDR4 PHY`，最大程度降低关键数据总线长度。
2. **模拟与高速 I/O 隔离**：`LPDDR4 PHY` 靠芯片右下边缘布局以就近连接封装凸点（Bump/Pad），`AON PMU/PLL` 置于左下角远离高翻转率 GPU 簇，减少电源地弹（Ground Bounce）耦合。
3. **SRAM 宏朝向与通道**：所有 6T SRAM 宏周围保留 ≥ 40 µm 的布线与 Tap Cell 通道，防止引脚出线拥塞。
4. **验证与再生成**：

```bash
python3 -m py_compile scripts/gen_soc_floorplan.py
python3 scripts/gen_soc_floorplan.py
```

执行脚本会自动执行全宏单元包围盒零重叠检查（`check_no_overlaps`），刷新 `docs/fmx_soc_floorplan_28nm.svg` 并输出结构化 JSON 摘要。
