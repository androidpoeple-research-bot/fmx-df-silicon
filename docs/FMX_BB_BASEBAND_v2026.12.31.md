# FMX-BB 无线通信基带加速器架构手册 (v2026.12.31)

## 1. 模块定位与设计目标

`FMX-BB`（`rtl/fmx_bb_modem.v`）是面向 **FMX-Pro / FMX-DF SoC** 的可综合 Verilog-2005 无线通信基带加速器，通过标准 **32-bit AXI4-Lite 从接口**挂载在系统外设总线上（推荐基地址 `0x5000`），并提供单线中断输出 `bb_irq`。

其接口命名与握手风格与现有 `rtl/fmx_uart_lite.v`、`rtl/fmx_axi4_lite_bridge.v` 保持完全一致，支持独立 AW/W 通道接收及背压。

内部集成 4 个典型 OFDM / 4G-LTE / 5G-NR / Wi-Fi 物理层基带引擎：
1. **Q1.15 复数基-2 FFT 蝶形引擎**（2 级流水线复数乘加，对称舍入与饱和）
2. **8 抽头有符号 Q1.15 FIR 信道均衡与脉冲成形滤波器**
3. **IEEE 802.3 CRC-32 硬件引擎 + 15-bit LFSR 加扰器**
4. **QPSK / 16-QAM 软判决 LLR 解映射器**（输出 4×8-bit 有符号对数似然比）

---

## 2. OFDM 收发基带流水线

```text
TX 发射链路（由 FMX-Pro 调度）:
  MAC 帧载荷
    -> [Engine 3] IEEE 802.3 CRC-32 (0xEDB88320) 附加帧校验
    -> [Engine 3] 15-bit LFSR 加扰 (x^15 + x^14 + 1)
    -> 软件/查表 QPSK/16-QAM 符号映射
    -> [Engine 1] IFFT 基-2 蝶形级联迭代
    -> [Engine 2] 8-Tap FIR 脉冲成形滤波
    -> DAC / 射频前端

RX 接收链路（由 FMX-Pro 调度）:
  ADC / 射频前端
    -> [Engine 2] 8-Tap FIR 信道均衡与匹配滤波
    -> [Engine 1] FFT 基-2 蝶形级联迭代
    -> [Engine 4] QPSK / 16-QAM 软判决 LLR 解映射
    -> 软件 Viterbi / LDPC 译码
    -> [Engine 3] 15-bit LFSR 解扰（自逆异或）
    -> [Engine 3] IEEE 802.3 CRC-32 帧完整性校验
```

---

## 3. MMIO 寄存器映射表（相对于基地址 `0x5000`）

| 偏移 | 名称 | 权限 | 位域说明 |
|------|------|------|----------|
| `0x00` | `CTRL` | R/W | `[0]` `irq_en` 全局中断使能；`[1]` `fft_start` (W1S)；`[2]` `crc_init` (W1S)；`[3]` `scr_init` (W1S)；`[4]` `fir_clear` (W1S)；`[5]` `mod_mode` (`0`=QPSK, `1`=16-QAM)；`[6]` `demap_start` (W1S)；`[7]` `scr_step_on_crc` |
| `0x04` | `STATUS` | R/W1C | `[0]` `fft_done`、`[1]` `fir_done`、`[2]` `demap_done`、`[3]` `crc_done`（写 1 清零）；`[4]` `fft_busy`（只读） |
| `0x10` | `FFT_A` | R/W | `{A_re[15:0], A_im[15:0]}`，有符号 Q1.15 |
| `0x14` | `FFT_B` | R/W | `{B_re[15:0], B_im[15:0]}`，有符号 Q1.15 |
| `0x18` | `FFT_W` | R/W | `{W_re[15:0], W_im[15:0]}`，旋转因子 `W`，有符号 Q1.15 |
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
| `0x54` | `VERSION` | R | 固定版本号 `0xFB01_0001` |

---

## 4. Q1.15 定点数学与核心算法

### 4.1 复数基-2 FFT 蝶形

给定有符号 Q1.15 输入 $A = A_r + j A_i$、$B = B_r + j B_i$ 与旋转因子 $W = W_r + j W_i$：

- **Stage 1**（寄存 4 个 32-bit 有符号乘法器结果）：
  - $p_{rr} = B_r W_r$, $p_{ii} = B_i W_i$, $p_{ri} = B_r W_i$, $p_{ir} = B_i W_r$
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

约定正 LLR 表示比特 `0` 概率更高，负 LLR 表示比特 `1` 概率更高：

- **QPSK (`mod_mode = 0`)**：
  - $\text{LLR}_0 = \text{sat}_8(I \gg 7)$，$\text{LLR}_1 = \text{sat}_8(Q \gg 7)$，$\text{LLR}_2 = \text{LLR}_3 = 0$
- **16-QAM (`mod_mode = 1`)**（星座点位于 $\pm 0.25/\pm 0.75$，门限 $T = 0.5 \equiv 16384$）：
  - $\text{LLR}_0 = \text{sat}_8(I \gg 7)$，$\text{LLR}_1 = \text{sat}_8((16384 - |I|) \gg 7)$
  - $\text{LLR}_2 = \text{sat}_8(Q \gg 7)$，$\text{LLR}_3 = \text{sat}_8((16384 - |Q|) \gg 7)$

---

## 5. FMX-Pro DSP 核调度流程

1. **初始化**：写入 `CTRL[0]=1` 开启 `bb_irq`，按需配置 `FIR_COEFF_01..67` 与 `SCR_SEED`。
2. **FFT 蝶形批处理**：循环写入 `FFT_A`/`FFT_B`/`FFT_W` 并置位 `CTRL[1]`；等待 `bb_irq` 或轮询 `STATUS[0]`，读取 `FFT_Y0`/`FFT_Y1`，写 `STATUS=1` 清除标志。
3. **均衡滤波**：连续写入 `FIR_IN`，每拍从 `FIR_OUT` 读取均衡后采样；完毕后写 `STATUS=2` 清除 `fir_done`。
4. **软解映射**：设置 `CTRL[5]` 选择调制阶数，写入 `DEMAP_IQ` 并置位 `CTRL[6]`，从 `DEMAP_LLR` 读取 4 路 8-bit LLR 送入后端译码器。
5. **加扰与 CRC 校验**：置位 `CTRL[2]`/`CTRL[3]` 复位，流式写入 `SCR_DATA`/`CRC_DATA`，读取 `CRC_OUT` 比对帧校验和。

---

## 6. 验证向量摘要 (`tb/tb_fmx_bb_modem.v`)

- `VERSION`：`0xFB01_0001`
- `FFT`：`W = 1+0j`、`W = 0-1j`、一般旋转因子 `W = 0.7071-0.7071j` 位精确校验
- `FIR`：冲激响应 `[8192, 4096, 2048, 1024, 0]` 与连续输入 `[8192, 12288, 6144]`
- `CRC-32`：`"123456789"` -> `0xCBF4_3926`；LFSR 加扰/解扰回环 `0xA5 -> scr -> 0xA5`
- `DEMAP`：QPSK 与 16-QAM 四象限全覆盖（`0x0000_7F7F` ~ `0x40C0_4040`）
- `bb_irq`：FFT / FIR / CRC / DEMAP 触发及 W1C 清零验证
