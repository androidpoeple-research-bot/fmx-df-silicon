# FMX-BB v2 无线通信基带加速器架构手册 (v2026.12.31)

## 1. 模块定位与设计目标

`FMX-BB v2`（`rtl/fmx_bb_modem.v`）是面向 **FMX-Pro / FMX-DF SoC v2** 的可综合 Verilog-2005 无线通信基带加速器，通过标准 **32-bit AXI4-Lite 从接口**挂载在系统外设总线上（**规范基地址 `0x5008_0000`**），并提供单线中断输出 `bb_irq`。

其接口命名与握手风格与现有 `rtl/fmx_uart_lite.v`、`rtl/fmx_axi4_lite_bridge.v` 保持一致，支持独立 AW/W 通道接收及背压。

### v2 核心新增特性
1. **第 5 时钟域 (`clk_rf_iq`, `rst_rf_n`) + 双时钟异步 Gray 指针 I/Q FIFO (`fmx_async_gray_fifo`)**：
   - 暴露 RF/ADC 接收流端口（`rf_rx_valid`, `rf_rx_ready`, `rf_rx_iq[31:0]`）与 RF/DAC 发射流端口（`rf_tx_valid`, `rf_tx_ready`, `rf_tx_iq[31:0]`），完全运行在独立异步 `clk_rf_iq` 时钟域。
   - 默认参数 `IQ_FIFO_AW = 10`（RX / TX 各 `1024 × 32b = 4 KB`），采用 2-FF Gray 指针同步器（`bin2gray` / `gray2bin`），数据阵列无异步复位以利综合为 SRAM/BRAM。
2. **8 KB Ping-Pong FFT SRAM (`2 × 1024 × 32b`)**：
   - 两块 4 KB 同步单端口 1RW SRAM（无异步复位，参数 `SRAM_AW = 10`），用于双缓冲帧级 I/Q 数据接收与蝶形原位计算。
3. **自主流式 DMA 主接口 (Streaming DMA Master)**：
   - 新增 DMA 请求/响应端口（`bb_dma_req_valid`, `bb_dma_req_ready`, `bb_dma_req_we`, `bb_dma_req_addr[31:0]`, `bb_dma_req_wdata[31:0]`, `bb_dma_resp_valid`, `bb_dma_resp_rdata[31:0]`）。
   - 支持 `clk_rf_iq -> RX Gray FIFO -> Ping-Pong SRAM -> Batch FFT 蝶形批处理 -> Streaming DMA 写回主存（并可选同步推入 TX Gray FIFO）` 全自主流水，**零逐蝶形 CPU MMIO 轮询**。

内部保留并完全向后兼容 4 个典型 OFDM / 4G-LTE / 5G-NR / Wi-Fi 物理层基带引擎：
1. **Q1.15 复数基-2 FFT 蝶形引擎**（2 级流水线复数乘加，对称舍入与饱和）
2. **8 抽头有符号 Q1.15 FIR 信道均衡与脉冲成形滤波器**
3. **IEEE 802.3 CRC-32 硬件引擎 + 15-bit LFSR 加扰器**
4. **QPSK / 16-QAM 软判决 LLR 解映射器**（输出 4×8-bit 有符号对数似然比）

---

## 2. 第 5 时钟域与自主流式 DMA 架构

```text
[clk_rf_iq 域]                                   [clk 系统域]
  ADC / RF RX (rf_rx_valid/ready/iq[31:0])
    -> u_rx_iq_fifo (4 KB Async Gray FIFO, 2-FF)
         -> Ping-Pong FFT SRAM Bank 0 / Bank 1 (2 x 4 KB, 1RW)
              -> Batch Radix-2 FFT Butterfly (使用 FFT_W 旋转因子)
                   -> Streaming DMA Master (bb_dma_req_*) -> 主存 @ DMA_BASE
                   -> (可选 tx_push_en) u_tx_iq_fifo (4 KB Async Gray FIFO, 2-FF)
  DAC / RF TX (rf_tx_valid/ready/iq[31:0])  <- skid reg <-
```

### 自主 DMA 状态机 (`dma_state[3:0]`)
- `0 DMA_IDLE`：等待 `dma_en && (dma_start || (pingpong_en && !rx_fifo_empty))`
- `1 DMA_FILL`：从 RX 异步 Gray FIFO 连续读取 `DMA_LEN` 个 32-bit I/Q 采样写入当前 `wr_bank`；完成后翻转 `wr_bank` 与 `proc_bank`
- `2 DMA_FFT_RD_A` / `3 DMA_FFT_RD_B`：从 `proc_bank` 读出蝶形输入对 `A`、`B`
- `4 DMA_FFT_EXEC`：执行 Stage 1 复数乘法（使用 `FFT_W`）
- `5 DMA_FFT_WR_Y0` / `6 DMA_FFT_WR_Y1`：舍入饱和后原位写回 `Y0`、`Y1`，直至整帧处理完毕
- `7 DMA_WB_RD` / `8 DMA_WB_REQ`：逐字读出 `proc_bank` 并发起 DMA 写回 `DMA_BASE + idx * 4`（可选同步推入 TX Gray FIFO）；全部完成后置位 `dma_done` / `fft_frame_done` 并触发 `bb_irq`（若 `dma_irq_en=1`）

---

## 3. MMIO 寄存器映射表（规范基地址 `0x5008_0000`）

| 偏移 | 名称 | 权限 | 位域说明 |
|------|------|------|----------|
| `0x00` | `CTRL` | R/W | `[0]` `irq_en` 全局中断使能；`[1]` `fft_start` (W1S)；`[2]` `crc_init` (W1S)；`[3]` `scr_init` (W1S)；`[4]` `fir_clear` (W1S)；`[5]` `mod_mode` (`0`=QPSK, `1`=16-QAM)；`[6]` `demap_start` (W1S)；`[7]` `scr_step_on_crc` |
| `0x04` | `STATUS` | R/W1C | `[0]` `fft_done`、`[1]` `fir_done`、`[2]` `demap_done`、`[3]` `crc_done`（写 1 清零）；`[4]` `fft_busy`（只读） |
| `0x10` | `FFT_A` | R/W | `{A_re[15:0], A_im[15:0]}`，有符号 Q1.15 |
| `0x14` | `FFT_B` | R/W | `{B_re[15:0], B_im[15:0]}`，有符号 Q1.15 |
| `0x18` | `FFT_W` | R/W | `{W_re[15:0], W_im[15:0]}`，旋转因子 `W`，有符号 Q1.15（同时供 Batch FFT 自主流水线使用，复位默认 `1+0j`） |
| `0x1C` | `FFT_Y0` | R | `{Y0_re[15:0], Y0_im[15:0]}`，蝶形输出 `A + W*B` |
| `0x20` | `FFT_Y1` | R | `{Y1_re[15:0], Y1_im[15:0]}`，蝶形输出 `A - W*B` |
| `0x24` | `FIR_IN` | W/R | 写：推入 Q1.15 采样 `wdata[15:0]` 并触发单拍卷积；读：符号扩展后的最近输入采样 |
| `0x28` | `FIR_OUT` | R | 符号扩展后的 Q1.15 滤波输出 |
| `0x2C` | `FIR_COEFF_01` | R/W | `{h1[15:0], h0[15:0]}` |
| `0x30` | `FIR_COEFF_23` | R/W | `{h3[15:0], h2[15:0]}` |
| `0x34` | `FIR_COEFF_45` | R/W | `{h5[15:0], h4[15:0]}` |
| `0x38` | `FIR_COEFF_67` | R/W | `{h7[15:0], h6[15:0]}` |
| `0x3C` | `CRC_DATA` | W/R | 写：输入字节 `wdata[7:0]` 更新 CRC-32；读：内部 `crc_reg` 原始值 |
| `0x40` | `CRC_OUT` | R | 最终异或输出 `~crc_reg`（标准 `"123456789"` -> `0xCBF43926`） |
| `0x44` | `SCR_DATA` | W/R | 写：15-bit LFSR 推进 8 拍并与 `wdata[7:0]` 异或；读：`{1'b0, lfsr[14:0], 8'd0, out[7:0]}` |
| `0x48` | `SCR_SEED` | R/W | `[14:0]` LFSR 初始种子（复位默认 `15'h4A95`，写入非零值生效） |
| `0x4C` | `DEMAP_IQ` | R/W | `{I[15:0], Q[15:0]}`，接收复数符号，有符号 Q1.15 |
| `0x50` | `DEMAP_LLR` | R | `{llr3[7:0], llr2[7:0], llr1[7:0], llr0[7:0]}`，4×8-bit 有符号 LLR |
| `0x54` | `VERSION` | R | 固定版本号 `0xFB02_0001`（FMX-BB v2） |
| `0x58` | `DMA_BASE` | R/W | 32-bit DMA 写回目标基地址 |
| `0x5C` | `DMA_LEN` | R/W | `[11:0]` 每帧 32-bit I/Q 字数（复位默认 `8`，最大 `SRAM_DEPTH`） |
| `0x60` | `DMA_CTRL` | R/W | `[0]` `dma_en`；`[1]` `dma_start` (W1S)；`[2]` `pingpong_en`；`[3]` `tx_push_en`；`[4]` `dma_irq_en`；`[5]` `dma_soft_rst` (W1S) |
| `0x64` | `DMA_STATUS` | R/W1C | `[0]` `dma_done` (W1C)；`[1]` `dma_busy` (R)；`[2]` `active_bank` (R)；`[3]` `rx_fifo_empty` (R)；`[4]` `tx_fifo_full` (R)；`[5]` `fft_frame_done` (W1C)；`[9:6]` `dma_state` (R)；`[21:10]` `dma_words_done[11:0]` (R) |

---

## 4. Q1.15 定点数学与核心算法

### 4.1 复数基-2 FFT 蝶形
给定有符号 Q1.15 输入 $A = A_r + j A_i$、$B = B_r + j B_i$ 与旋转因子 $W = W_r + j W_i$：
- **Stage 1**（寄存 4 个 32-bit 有符号乘法器结果）：$p_{rr} = B_r W_r$, $p_{ii} = B_i W_i$, $p_{ri} = B_r W_i$, $p_{ir} = B_i W_r$
- **Stage 2**（36-bit 扩展加减、加 $2^{14}=16384$ 舍入、算术右移 15 位并饱和到 $[-32768, 32767]$）：
  - $WB_r = \text{sat}_{16}((p_{rr} - p_{ii} + 16384) \gg 15)$
  - $WB_i = \text{sat}_{16}((p_{ri} + p_{ir} + 16384) \gg 15)$
  - $Y_0 = \text{sat}_{16}(A + WB)$, $Y_1 = \text{sat}_{16}(A - WB)$

### 4.2 8 抽头 FIR 滤波器
每次向 `FIR_IN` 写入新采样 $x[n]$ 时，延迟线同步移位 $d[0]=x[n], d[k]=d[k-1]$，并在 36-bit 累加器上完成乘加、舍入与饱和：
$$y[n] = \text{sat}_{16}\!\left(\left(\sum_{k=0}^{7} d[k] \cdot h[k] + 16384\right) \gg 15\right)$$

### 4.3 IEEE 802.3 CRC-32 与 15-bit LFSR 加扰
- **CRC-32**：采用反射多项式 `0xEDB88320`，初值 `0xFFFFFFFF`，读出 `CRC_OUT` 时按位取反。对 ASCII `"123456789"` 连续写入后读出精确等于 `0xCBF43926`。
- **15-bit LFSR**：生成多项式 $x^{15} + x^{14} + 1$，每写入 1 字节推进 8 拍，反馈比特按 LSB 优先异或到输入字节；用相同种子重载即可自逆解扰。

### 4.4 QPSK / 16-QAM 软判决 LLR 解映射
- **QPSK (`mod_mode = 0`)**：$\text{LLR}_0 = \text{sat}_8(I \gg 7)$，$\text{LLR}_1 = \text{sat}_8(Q \gg 7)$，$\text{LLR}_2 = \text{LLR}_3 = 0$
- **16-QAM (`mod_mode = 1`)**（门限 $T = 0.5 \equiv 16384$）：
  - $\text{LLR}_0 = \text{sat}_8(I \gg 7)$，$\text{LLR}_1 = \text{sat}_8((16384 - |I|) \gg 7)$
  - $\text{LLR}_2 = \text{sat}_8(Q \gg 7)$，$\text{LLR}_3 = \text{sat}_8((16384 - |Q|) \gg 7)$

---

## 5. 验证向量摘要 (`tb/tb_fmx_bb_modem.v`)

- `VERSION`：`0xFB02_0001`（基地址 `0x5008_0000`）
- `FFT`：`W = 1+0j`、`W = 0-1j`、一般旋转因子 `W = 0.7071-0.7071j` 位精确校验
- `FIR`：冲激响应 `[8192, 4096, 2048, 1024, 0]` 与连续输入 `[8192, 12288, 6144]`
- `CRC-32`：`"123456789"` -> `0xCBF4_3926`；LFSR 加扰/解扰回环 `0xA5 -> scr -> 0xA5`
- `DEMAP`：QPSK 与 16-QAM 四象限全覆盖（`0x0000_7F7F` ~ `0x40C0_4040`）
- `CDC + Ping-Pong + DMA`：`clk = 10 ns` 与异步 `clk_rf_iq = 17 ns` 非整数时钟比下连续推入 2 帧 8 字 I/Q，验证 Gray 指针 FIFO 无丢失传输、`active_bank` 0->1 切换、零逐蝶形 CPU 轮询 DMA 突发写回（地址 `0x2000_0000 + idx*4`）以及 TX 异步 FIFO 回环输出
- `bb_irq`：FFT / FIR / CRC / DEMAP / DMA 触发及 W1C 清零验证
- 成功标志：`PASS: tb_fmx_bb_modem`
