# FMX 异构 SoC v2 全芯片架构与诚实 28nm 版图排布手册

**版本**: `v2026.12.31`（Tavern v6 Cold Arbiter 定案蓝图）
**对应分支**: `feat-soc-fp-v2-12311700`
**存储与一致性控制器**: `rtl/fmx_opi_qspi_mem.v`（自检平台：`tb/tb_fmx_opi_qspi.v`）
**版图图谱**: `docs/fmx_soc_floorplan_28nm.svg`（由 `scripts/gen_soc_floorplan.py` 自动生成并执行硬断言校验）

---

## 1. 全芯片架构总览（v2 定案）

FMX 异构 SoC v2 采用 **Ultra + Nano 双核** 与 **64-bit Cap-NoC** 互连架构，彻底淘汰 v1 中引发物理 DRC 与模拟缩放失真的冗余组件：

- **主控核 `FMX-Ultra` (`0.105 mm²`)**：16-slot 发射窗、L1/BHT 分片 SRAM，负责主机控制、OS/调度与 GPU/基带任务下发。
- **常开安全/PMU 核 `FMX-Nano` (`0.043 mm²`)**：低功耗常开控制、安全策略监控、电源域上电时序与防火墙配置。
- **互连核心 `Cap-NoC 64b` (`0.095 mm²`)**：64-bit 能力/权限感知交叉开关，集成 CMO 与 DMA Fence 一致性监视通道。
- **计算加速器**：
  - `FMX-G Nano v2` (`0.180 mm²` 逻辑 + 同步 SRAM，配合 64 KB Tile SRAM)
  - `FMX-BB v2` (`0.140 mm²` 逻辑 + Gray-FIFO 跨时钟域缓冲，配合 32 KB BB/FIFO SRAM)
- **片外存储与一致性控制器 `fmx_opi_qspi_mem` (`0.195 mm²` unscaled PHY/Ctrl)**：
  - **8-bit OPI / HyperRAM PSRAM 控制器**（R/W 突发传输，可配置 `OPI_LATENCY = 4`）
  - **QSPI Flash XIP / DMA 控制器**（只读保护，向 QSPI 地址窗口写入硬件直接返回 `resp_err = 1`）
  - **显式 CMO / DMA Fence 一致性单元**：追踪 `cmo_clean_req`、`cmo_inv_req`、`cmo_done`、`gpu_dma_busy`、`bb_dma_busy`、`fence_req`、`fence_ack`，在所有待决 CMO 与 DMA 突发完全排空前阻断所有权交接。
- **模拟与系统基础**：`Analog Top / 2x PLL / POR`（`0.220 mm²` unscaled，独占安静模拟边）、`Peripherals / PLIC / Debug`（`0.065 mm²`）。

---

## 2. 被否决方案（Killed Alternatives）

1. **删除 `FMX-Pro`**：消除 v1 版图中 `FMX-Pro` 与 `L1$` 之间仅 `30 µm` 的 DRC 间距违规，同时精简双核职责边界（Ultra 主控 + Nano 常开）。
2. **删除 `LPDDR4-3200 PHY`**：否决对模拟/高速硬宏直接套用 `0.42×` 数字面积缩放系数的乐观假设，以及单排焊盘容量与封装成本失配问题；改用 **8-bit OPI PSRAM + QSPI Flash** 的诚实 unscaled PHY/Ctrl 预算。
3. **否决单一整块 SRAM 高密度假设**：28nm 碎裂化混合小容量宏（4–64 KB，阵列效率 22%–55%）无法达到 TSMC 28nm 6T HD `961.2 KB/mm²` 理论上限，v2 采用 **`0.654 mm²`（有效 `391.4 KB/mm²`）** 诚实预算并写入 Python 硬断言。

---

## 3. 五个显式时钟域与复位架构

| 时钟域 | 典型频率 (28nm) | 驱动模块 | 跨时钟域 (CDC) 策略 |
| --- | --- | --- | --- |
| `clk_cpu` | 600–800 MHz | `PD_CPU` (`FMX-Ultra`, 32KB L1/BHT) | 异步握手桥接入 `clk_noc` |
| `clk_noc` | 400–500 MHz | `SYS` (`Cap-NoC 64b`, 256KB SRAM 共享体, `OPI/QSPI`) | 主系统同步互连域 |
| `clk_gpu` | 400–600 MHz | `PD_GPU` (`FMX-G Nano v2`, 64KB Tile SRAM) | 异步 DMA 队列 + Fence 栅栏同步 |
| `clk_aon` | 32 kHz / 26 MHz | `PD_AON` (`FMX-Nano`, `Periph/PLIC/Debug`) | 双触发器同步器 + 异步复位同步释放 |
| `clk_rf_iq` | 40–160 MHz | `PD_BB` (`FMX-BB v2`) | Gray 码异步 FIFO（Gray-FIFO）桥接 |

复位策略：全芯片采用低有效异步复位 `rst_n`，各电源岛经由 `PD_AON` 执行 **Isolation 钳位 → 上电 → 复位释放 → 解除隔离** 时序。

---

## 4. 单排焊盘环（Pad Ring）预算

采用 **55 µm 节距单排焊盘环**，裸片四周理论容量 **138–145 pads**，实际使用 **104 pads**（预留 **34–41 spare**，并硬断言 `pads <= 138`）：

| 焊盘分类 | 数量 | 布局与隔离约束 |
| --- | ---: | --- |
| `OPI PSRAM` | 12 | 紧邻右下 `IO_MEM` 宏就近出线 |
| `QSPI Flash` | 6 | 与 OPI 同侧集中布置，减少走线偏斜 |
| `RF I/Q` | 18 | 靠近 `PD_BB`，与数字开关噪声隔离 |
| `Periph / JTAG` | 28 | UART / Timer / Debug / GPIO |
| `Analog` | 8 | **专用安静模拟边（Quiet Analog Edge）** |
| `VDD / VSS` | 32 | 全局电源地回流与去耦支撑 |
| **合计** | **104** | **容量 138–145，余量 34–41** |

---

## 5. 诚实 28nm 面积/功耗与碎裂化 SRAM 预算

- **裸片外框（Die Outline）**: `2.60 mm × 2.00 mm = 5.20 mm²`（含 `0.14 mm` 四周单排 Pad Ring）
- **核心区域（Core Region）**: `2.32 mm × 1.72 mm = 3.9904 mm²`
- **宏单元净面积**: **`1.697 mm²`**（占核心区 **`42.5%`**）
- **预估 28nm 功耗**: **`291.2 mW`**
- **256 KB 碎裂化混合 SRAM**: 总面积 **`0.654 mm²`**，有效密度 **`391.4 KB/mm²`**，单宏最高密度 **`492.3 KB/mm²`**（硬断言 `<= 650.0 KB/mm²`，远低于 TSMC 28nm 6T HD `961.2 KB/mm²` 理论上限）

| 宏单元 | 电源岛 | 时钟域 | 28nm 面积 (mm²) | 预估功耗 (mW) | 备注 / 密度 |
| --- | --- | --- | ---: | ---: | --- |
| `FMX-Ultra` | `PD_CPU` | `clk_cpu` | 0.105 | 45.0 | 主控核（45nm 实测 0.2330 mm² 基准） |
| `FMX-Nano` | `PD_AON` | `clk_aon` | 0.043 | 9.4 | 常开安全/PMU 核（45nm 实测 0.0952 mm² 基准） |
| `Cap-NoC 64b` | `SYS` | `clk_noc` | 0.095 | 21.0 | 64-bit 交叉开关 + CMO/Fence 监视 |
| `SRAM L1/BHT` (32KB) | `PD_CPU` | `clk_cpu` | 0.114 | 10.5 | 碎裂混合宏：`280.7 KB/mm²` |
| `SRAM GPU Tile` (64KB) | `PD_GPU` | `clk_gpu` | 0.160 | 19.0 | 碎裂混合宏：`400.0 KB/mm²` |
| `SRAM L2 Bank 0` (64KB) | `SYS` | `clk_noc` | 0.130 | 14.5 | 碎裂混合宏：`492.3 KB/mm²` |
| `SRAM L2 Bank 1` (64KB) | `SYS` | `clk_noc` | 0.130 | 14.5 | 碎裂混合宏：`492.3 KB/mm²` |
| `SRAM BB/FIFO` (32KB) | `SYS` | `clk_noc` | 0.120 | 9.8 | 碎裂混合宏：`266.7 KB/mm²` |
| `FMX-G Nano v2` | `PD_GPU` | `clk_gpu` | 0.180 | 58.0 | 逻辑 + 同步 SRAM |
| `FMX-BB v2` | `PD_BB` | `clk_rf_iq` | 0.140 | 42.0 | 逻辑 + Gray-FIFO |
| `OPI PSRAM + QSPI PHY/Ctrl` | `IO_MEM` | `clk_noc` | 0.195 | 28.0 | **Unscaled** 硬核/控制器 |
| `Analog Top / 2x PLL / POR` | `PD_ANALOG` | `clk_aon` | 0.220 | 14.0 | **Unscaled** 模拟硬 IP（安静模拟边） |
| `Peripherals / PLIC / Debug` | `PD_AON` | `clk_aon` | 0.065 | 5.5 | UART / Timer / PLIC / JTAG |
| **合计（13 个物理宏）** | — | — | **1.697** | **291.2** | **256 KB SRAM = 0.654 mm²** |

---

## 6. 诚实 Roofline 分析与 256 KB Tiling 缓解策略

在放弃 LPDDR4-3200、转向 **8-bit OPI PSRAM** 后，片外带宽成为显式受限资源，工作负载的算术强度（Arithmetic Intensity）拐点为：

- **FP32 / 标量基准屋顶拐点**: **`22.2 OP/B`**
- **INT8 / 矢量或高吞吐工况拐点**: **`88.9 OP/B`**

缓解措施：
1. **256 KB 片上 Tiling（分块驻留）**：将 GPU 渲染瓦片（Tile）、基带 OFDM/FEC 帧缓冲及热数据严格限制在 256 KB 混合 SRAM 内完成复用，最大限度降低片外 OPI PSRAM 访问频次。
2. **CMO + DMA Fence 零竞态交接**：在 CPU、GPU 与基带之间传递缓冲所有权前，硬件强制等待 `cmo_done` 且 `gpu_dma_busy == 0`、`bb_dma_busy == 0` 后才拉高 `fence_ack`，避免反复刷写片外内存。
3. **QSPI XIP 硬件只读隔离**：启动代码与只读常量直接从 QSPI Flash XIP 读取，任何越权写操作被立即拦截（`resp_err = 1`）。

---

## 7. 硬断言校验与再生成

```bash
python3 -m py_compile scripts/gen_soc_floorplan.py
python3 scripts/gen_soc_floorplan.py
```

脚本自动执行的全部硬断言（当前结果：**全部 PASS**）：
- 零重叠（`overlaps = 0`），所有宏严格位于核心区 `[0.14..2.46] × [0.14..1.86] mm` 内
- 任意两宏最小间距 `min_gap_um = 50.0 µm`（满足 `>= 40.0 µm` DRC 通道要求）
- 所有 SRAM 宏密度 `<= 650.0 KB/mm²`（最高 `492.3 KB/mm²`，有效 `391.4 KB/mm²`，低于 `961.2 KB/mm²` 上限）
- 单排焊盘总数 `104 <= 138`（余量 `34–41`）
- `FMX-Pro` 与 `LPDDR4-3200 PHY` 已确认从宏清单移除
