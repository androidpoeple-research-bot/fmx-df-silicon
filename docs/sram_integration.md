# FMX-DF SRAM Macro & Dual-Bank Scratchpad Integration Guide

## 1. Overview

This note specifies the synthesizable Verilog-2005 6T SRAM macro wrappers (`rtl/fmx_sram_macros.v`) and the conflict-free 16 KB Dual-Bank Ping-Pong Scratchpad (`rtl/fmx_dual_bank_spad.v`) designed for the FMX-DF processor family (`FMX-Nano`, `FMX-Pro`, `FMX-Ultra`).

All wrappers share a clean synchronous **1-cycle read/write** interface and switch seamlessly between behavioral simulation arrays and FakeRAM45 / OpenROAD hard-macro blackboxes via `` `define USE_HARD_SRAM_MACRO ``.

---

## 2. SRAM Macro Wrapper Interfaces

| Module | Geometry | Capacity | Addr Bits | Data Bits | Write Mask | Macro Hook (`USE_HARD_SRAM_MACRO`) | Role |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `fmx_sram_1rw_4096x32` | 4096 × 32 | 16 KB | `[11:0]` | `[31:0]` | `[3:0]` (byte) | `fakeram45_4096x32` | Unified 16 KB data SRAM |
| `fmx_sram_1rw_2048x32` | 2048 × 32 | 8 KB | `[10:0]` | `[31:0]` | `[3:0]` (byte) | `fakeram45_2048x32` | Bank 0 / Bank 1 in 16 KB ping-pong scratchpad |
| `fmx_sram_1rw_512x24` | 512 × 24 | 1.5 KB | `[8:0]` | `[23:0]` | `[2:0]` (byte) | `fakeram45_512x24` | Tag + valid + dirty/meta array for 16–32 KB L1/I-Cache |

### Common Pin Contract
- `clk`: Rising-edge synchronous SRAM clock.
- `ce`: Active-high chip enable.
- `we`: Active-high write enable (`1` = write, `0` = read).
- `wmask`: Active-high byte write mask (expanded internally to bit-level `w_mask_in` when targeting FakeRAM45).
- `addr`, `wdata`, `rdata`: Word-addressed synchronous read/write ports.

---

## 3. FakeRAM45 / OpenROAD Macro Specs (LEF/LIB Reference)

When integrating with OpenROAD / Nangate45 (`FakeRAM45` generator), supply matching `.lef` and `.lib` views using the pin names instantiated inside the `` `ifdef USE_HARD_SRAM_MACRO `` branches:

- `clk` (clock input)
- `ce_in` (chip enable input, active high)
- `we_in` (write enable input, active high)
- `w_mask_in[DATA_W-1:0]` (bit write mask input, active high)
- `addr_in[ADDR_W-1:0]` (word address input)
- `wd_in[DATA_W-1:0]` (write data input)
- `rd_out[DATA_W-1:0]` (registered read data output)

### Recommended FakeRAM45 JSON Configuration Snippet
```json
{
  "tech_nm": 45,
  "voltage": 1.1,
  "srams": [
    { "name": "fakeram45_4096x32", "width": 32, "depth": 4096, "banks": 2 },
    { "name": "fakeram45_2048x32", "width": 32, "depth": 2048, "banks": 1 },
    { "name": "fakeram45_512x24",  "width": 24, "depth": 512,  "banks": 1 }
  ]
}
```

---

## 4. Dual-Bank Scratchpad & Async DMA Ping-Pong Architecture

`fmx_dual_bank_spad` instantiates two `fmx_sram_1rw_2048x32` macros (`u_bank0`, `u_bank1`) for a total of **16 KB** of single-cycle SRAM:

- **Zero Port Contention**:
  - `active_bank` is routed exclusively to the CPU compute port (`cpu_req_*`, `cpu_resp_*`).
  - `~active_bank` (shadow bank) is routed exclusively to the DMA refill/writeback port (`dma_req_*`, `dma_resp_*`).
  - Both ports can issue simultaneous reads/writes every clock cycle (`overlap_cyc_cnt`).
- **Hardware Arena Bounds Check**:
  - Matches `fmx_df_family`'s 16-bit word-addressed `arena_limit` CSR.
  - Any CPU access with `(cpu_req_addr >= arena_limit) || (cpu_req_addr >= 2048)` is blocked before reaching SRAM, suppresses `cpu_resp_valid`, and latches sticky `trap_oob`.
- **Zero-Bubble Atomic `bank_swap`**:
  - Pulsing `bank_swap` when `!dma_busy && !trap_oob` flips `active_bank`, clears `shadow_ready`, and pulses `swap_ack`.
  - Registered `cpu_resp_bank` and `dma_resp_bank` track the bank that served the previous-cycle read so a read issued on the swap edge returns data from the pre-swap bank without corruption.

---

## 5. Estimated Area & Access-Time Budget (45nm / 28nm)

Approximate 6T SRAM compiler / FakeRAM scaling estimates (single-port, TT corner, 1.0–1.1 V; verify against foundry-signed `.lib`/`.lef` before tapeout):

| Macro | Bits | 45nm Est. Area (mm²) | 45nm Est. Access (ns) | 28nm Est. Area (mm²) | 28nm Est. Access (ns) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `4096x32` (16 KB) | 131,072 | ~0.075–0.110 | ~0.95–1.25 | ~0.028–0.042 | ~0.55–0.75 |
| `2048x32` (8 KB) | 65,536 | ~0.042–0.062 | ~0.75–1.00 | ~0.016–0.025 | ~0.45–0.65 |
| `512x24` (1.5 KB Tag) | 12,288 | ~0.012–0.020 | ~0.55–0.75 | ~0.005–0.008 | ~0.32–0.48 |
| **Dual-Bank 16 KB (2×8 KB)** | 131,072 | ~0.084–0.124 | ~0.75–1.00 | ~0.032–0.050 | ~0.45–0.65 |

### Trade-Off Note
Two 8 KB banks (`2× fmx_sram_1rw_2048x32`) carry roughly **10–15% area overhead** compared to a single 16 KB macro (`fmx_sram_1rw_4096x32`), while delivering:
1. **Shorter bitlines** (~15–20% faster access time, easier GHz timing closure on 28nm).
2. **True conflict-free ping-pong overlap** (100% hidden DRAM DMA refill latency without multi-ported 8T bitcell overhead).

---

## 6. Verification

Standalone simulation testbench: `tb/tb_dual_bank_spad.v`
- Verifies 64 consecutive cycles of simultaneous CPU Bank 0 writes and DMA Bank 1 refills (`overlap_cyc_cnt == 64`).
- Verifies byte-level write masking (`wmask = 4'b0010`).
- Verifies read-on-swap-edge safety and atomic `bank_swap` (`active_bank` `0 -> 1`, `shadow_ready` cleared).
- Verifies post-swap full data integrity on both banks.
- Verifies sticky `trap_oob` assertion on `cpu_req_addr == arena_limit`.
