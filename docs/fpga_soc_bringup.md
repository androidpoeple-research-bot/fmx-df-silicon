# FMX-DF SoC FPGA 启动与 Bring-Up 指南

本文档面向 Issue #23 Stage 3，说明可综合启动版 SoC 顶层 `rtl/fmx_soc_boot_top.v` 的地址映射、BootROM `.hex` 生成流程、Artix-7 / ECP5 BRAM 映射以及 UART 波特率计算。

## 1. 系统架构

```text
  BootROM (4KB, 1024x32)
            |
            v
       fmx_nano  <---- fmx_debug_tap <----> fmx_precise_exc
        |     |                                (CSR / Trap)
   word 0x0000..0x0FFF                 word 0x1000..0x1FFF
        |                                     |
        v                                     v
  BRAM Scratchpad                    fmx_axi4_lite_bridge
  (16KB, 4096x32)                        |           |
                                         v           v
                                 fmx_uart_lite  fmx_timer_lite
                                 (0x4000..400F) (0x4040..404F)
```

## 2. MMIO 地址映射表

`fmx_nano` 内核总线使用 16 位**字地址**；`fmx_axi4_lite_bridge` 自动左移 2 位转换为 32 位**字节地址**。默认 `ARENA_LIMIT = 16'h2000`（覆盖 32KB 字地址空间），越界访问将触发 `trap_oob`。

| 区域 / 寄存器 | 字地址 (`fmx_nano`) | 字节地址 (`AXI4-Lite`) | 位宽 / 权限 | 说明 |
|---|---:|---:|:---:|---|
| Scratchpad SRAM | `0x0000`..`0x0FFF` | `0x0000_0000`..`0x0000_3FFF` | 32b R/W | 16KB 单周期同步 BRAM |
| UART `TX_DATA` | `0x1000` | `0x0000_4000` | 32b R/W | 写入低 8 位推入 4B TX FIFO |
| UART `RX_DATA` | `0x1001` | `0x0000_4004` | 32b R | 读取低 8 位并清零 `rx_valid` / `rx_overrun` |
| UART `STATUS` | `0x1002` | `0x0000_4008` | 32b R | `[3]=tx_full, [2]=rx_overrun, [1]=rx_valid, [0]=tx_busy` |
| UART `BAUD_DIV` | `0x1003` | `0x0000_400C` | 32b R/W | 每比特时钟周期数（运行时最小钳位为 1） |
| Timer `MTIME_LO` | `0x1010` | `0x0000_4040` | 32b R/W | 32 位自由运行周期计数器 |
| Timer `MTIMECMP_LO` | `0x1011` | `0x0000_4044` | 32b R/W | 32 位比较阈值（复位值 `0xFFFF_FFFF`） |
| Timer `CTRL` | `0x1012` | `0x0000_4048` | 32b R/W | `[2]=irq_pending(RO), [1]=irq_en, [0]=en` |
| Timer `RESERVED` | `0x1013` | `0x0000_404C` | 32b R | 固定返回 `0` |

**中断路由**：`irq_lines_mux = ext_irq_lines | {6'd0, uart_rx_irq, timer_irq}`，其中 `timer_irq` 对应 bit 0、`uart_rx_irq` 对应 bit 1。

## 3. BootROM `.hex` 编译与加载（`v2026.12.31-isa1.1`）

1. 使用仓库汇编器将 FMX-DF ISA v1.1 源码编译为 `.hex`：
   ```bash
   python3 tools/fmx_asm.py --self-test
   python3 tools/fmx_asm.py boot.s -o boot.hex
   ```
2. 实例化 `fmx_soc_boot_top` 时传入参数：
   ```verilog
   fmx_soc_boot_top #(
       .BOOT_HEX_FILE("boot.hex"),
       .BAUD_DIV(434),         // 50 MHz @ 115200 bps
       .ARENA_LIMIT(16'h2000)
   ) u_soc ( ... );
   ```
3. 若 `BOOT_HEX_FILE` 留空（`""`），模块将自动装载内置 14 条 ISA v1.1 启动程序：配置定时器阈值 `64` 并使能中断，随后通过 UART 连续发送 ASCII 字符串 `"FMX"`。

## 4. FPGA BRAM 映射估算

| 存储体 | 逻辑规格 | 综合属性 | Xilinx Artix-7 (`RAMB36E1`) | Lattice ECP5 (`DP16KD`) |
|---|---|---|---|---|
| BootROM | 1024 × 32b (4KB) | `(* rom_style = "block" *)` | 1 × RAMB36E1 | 2 × DP16KD |
| Scratchpad | 4096 × 32b (16KB) | `(* ram_style = "block" *)` | 4 × RAMB36E1 | 8 × DP16KD |
| **合计** | **20KB** | **标准同步单周期模板** | **5 × RAMB36E1** | **10 × DP16KD** |

## 5. UART 波特率分频计算

公式：`BAUD_DIV = round(F_clk / BaudRate)`（8N1 格式，每帧 10 bit）。

| 场景 | 系统时钟 `F_clk` | 目标波特率 | `BAUD_DIV` | 实际波特率 | 误差 |
|---|---:|---:|---:|---:|---:|
| RTL 快速仿真 | 任意 | — | `4` | `F_clk / 4` | 0% |
| FPGA 50 MHz | 50,000,000 Hz | 115,200 | `434` | 115,207 bps | +0.006% |
| FPGA 100 MHz | 100,000,000 Hz | 115,200 | `868` | 115,207 bps | +0.006% |
| FPGA 100 MHz | 100,000,000 Hz | 9,600 | `10417` | 9,599.7 bps | -0.003% |

## 6. 仿真命令（Icarus Verilog / Verilator）

```bash
# Icarus Verilog
iverilog -g2005 -o /tmp/tb_soc_boot \
  rtl/fmx_df_family.v \
  rtl/fmx_precise_exc.v \
  rtl/fmx_axi4_lite_bridge.v \
  rtl/fmx_debug_tap.v \
  rtl/fmx_uart_lite.v \
  rtl/fmx_timer_lite.v \
  rtl/fmx_soc_boot_top.v \
  tb/tb_fmx_soc_boot.v
vvp /tmp/tb_soc_boot
```

通过判据：
- 8N1 串口解码捕获 `"FMX"`（`0x46 0x4D 0x58`）
- `timer_irq` 置高且 `trap_oob == 0`、`axi_rd_err == 0`、`axi_wr_err == 0`
- `fmx_debug_tap` 读取 CSR `mtvec` (`0x0305`) 返回 `0x00000100`
