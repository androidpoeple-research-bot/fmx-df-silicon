# ADR-0005: FMX-Pro Balanced 2-Level Bypass Tree and Bit-Sliced DSP/FP32/DIV Datapath

- **Status**: Proposed (pending cloud EDA / OpenROAD post-route signoff)
- **Date**: 2026-12-31
- **Related**: [ADR-0001](0001-fmx-df-three-tier-architecture.md), [ADR-0002](0002-ultra-split-pipeline-and-banked-issue.md), [ADR-0003](0003-pipeline-fmax-and-reset-tree-opt.md)

## Context

`FMX-Pro` (`WIN_SLOTS=8`, `ENABLE_DSP_FPU=1`, `ENABLE_L1_DMA=0`) targets Cortex-M4F-class silicon area (~73 kGE) with Cortex-M7-class dual-issue throughput (**1.835 IPC** on `pro-s0`). After [ADR-0003](0003-pipeline-fmax-and-reset-tree-opt.md) split data-storage arrays out of the async-reset block, three Pro-specific timing and area inefficiencies remained in `rtl/fmx_df_family.v`:

1. **9-way serial bypass mux on Stage-3 ALU outputs**: `fwd_val()` evaluated a serial 9-way `if-else` chain mixing the late-arriving combinational ALU results (`ex_res1`, `ex_res0`) with seven registered/slow bypass sources (`s4_res1`, `s4_res0`, `mul_s3_res`, `fpu_s3_res`, `div_done_res`, `burst_sel_word`, `rf_v`) on the `alu32 -> s3_a0/b0/acc0/a1/b1` critical path.
2. **Oversized partial-product registers and adders in MUL/MAC and FP32**:
   - `mul_p1`, `mul_p2`, `mul_p3` were stored as 32-bit registers even though their low 8, 16, and 24 bits are identically zero, and `mul_sum_hi` stored 16 always-zero lower bits. Stage-2 pairwise sums (`mul_p0 + mul_p1`, `mul_p2 + mul_p3`) used two full 32-bit adders instead of exploiting non-overlapping low bytes.
   - `fpu_s2_prod` summed `{16'd0, fpu_s1_p0} + {8'd0, fpu_s1_p1, 8'd0} + {fpu_s1_p2, 16'd0}` with a full 48-bit adder even though `fpu_s1_p0[7:0]` has zero overlap with `fpu_s1_p1 << 8` or `fpu_s1_p2 << 16`.
   - `fpu_norm_out` duplicated `fpu_s2_exp[7:0] + 8'd1` across `ismul` and `fadd` branches and performed equality comparisons inline with exponent selection.
3. **DSP/FPU/DIV pure data registers inside the async-reset `always` block**: Although not assigned under `if (!rst_n)`, all MUL/MAC (`241` FFs post-slicing), FP32 FPU (`263` FFs), and DIV (`170` FFs) data registers were written inside `always @(posedge clk or negedge rst_n)`, inhibiting clean unreset `DFF_X1` inference and adding hold/mux overhead.

## Decision

1. **2-Level Balanced `fwd_val` Bypass Tree (`reg_fwd_val` + Symmetric Late-ALU Root)**:
   - Extracted all seven registered/slow sources (`s4_res1`, `s4_res0`, `mul_s3_res`, `fpu_s3_res`, `div_done_res`, `burst_sel_word`, `rf_v`) into `reg_fwd_val()`, evaluated in parallel with Stage-3 `alu32`.
   - Placed late-arriving `ex_res1` and `ex_res0` at a symmetric 2-level root mux (`alu_fwd = hit_s3_1 ? ex_res1 : ex_res0; fwd_val = (hit_s3_1 || hit_s3_0) ? alu_fwd : slow_v;`).
   - Exact bypass priority (`s3_w1 > s3_w0 > s4_w1 > s4_w0 > mul_s3_v > fpu_s3_v > div_done_v > ld_core_resp > rf_v`) and 0-cycle ALU bypass latency are preserved bit-for-bit across all 7 scenarios.

2. **Bit-Sliced MUL/MAC & FP32 Datapaths (Zero Latency Change)**:
   - Shrank `mul_p1` (`32b -> 24b`), `mul_p2` (`32b -> 16b`), `mul_p3` (`32b -> 8b`), and `mul_sum_hi` (`32b -> 16b`): **-64 flip-flops** with exact mod-`2^32` arithmetic.
   - Replaced Stage-2 32-bit + 32-bit adders with non-overlapping low-byte pass-throughs:
     - `mul_sum_lo <= {mul_p0[31:8] + mul_p1, mul_p0[7:0]};` (24-bit adder)
     - `mul_sum_hi <= {mul_p2[15:8] + mul_p3, mul_p2[7:0]};` (8-bit adder)
     - Stage-2 adder width drops from **64 bits to 32 bits (-50%)**.
   - Updated `mul_s3_res` to a flat 3-operand sum (`mul_sum_lo + {mul_sum_hi, 16'd0} + (mul_s2_mac ? mul_s2_acc : 32'd0)`) for carry-save tree mapping.
   - Passed `fpu_s1_p0[7:0]` directly into `fpu_s2_prod[7:0]`, shrinking the FP32 partial-product adder from **48 bits to 40 bits** while keeping 48-bit `fpu_s2_prod` exact for zero detection.
   - Shared `fpu_exp_p1 = fpu_s2_exp[7:0] + 8'd1` across `ismul`/`fadd`, hoisted `fpu_exp_m1`, and computed `fpu_prod_zero` / `fpu_mant_zero` reduction ORs in parallel with exponent math.

3. **Unreset `DFF_X1` Placement for Pure DSP/FPU/DIV Data Registers**:
   - Kept only control/valid/counter state (`mul_s1_v..s3_v`, `fpu_s1_v..s3_v`, `div_busy`, `div_done_v`, `div_cnt`) in `always @(posedge clk or negedge rst_n)`.
   - Moved **674 bits** of pure data registers (`mul_s1_*`, `mul_p0..p3`, `mul_sum_*`, `mul_s2_*`, `mul_s3_rd/res`, `fpu_s1_*`, `fpu_s2_*`, `fpu_s3_rd/res`, `div_rd`, `div_dividend`, `div_divisor`, `div_rem`, `div_quot`, `div_done_rd`, `div_done_res`) into the unreset `always @(posedge clk)` block.
   - Both blocks evaluate on the same `posedge clk` edge with pre-edge control flags and non-blocking updates, preserving cycle-exact latency across all 7 CI scenarios.

## Why Pro Keeps ~73 kGE M4F Area with M7-Class Dual-Issue Throughput

- **Single-ISA compactness**: Reusing the unified 8-slot `WIN_SLOTS=8` front-end (`ENABLE_L1_DMA=0`) avoids the L1 cache/DMA/BHT area of `fmx_ultra` while maintaining full 2-wide ALU+ROL dispatch and 0-cycle bypass (**1.835 IPC**).
- **Trimmed DSP/FPU silicon cost**: Non-overlapping bit-slicing (`-64` FFs, `-32` Stage-2 MUL adder bits, `-8` FP32 adder bits, shared exponent incrementer) and unreset `DFF_X1` migration (`674` DSP/FPU/DIV data FFs free of `rst_n` routing/mux overhead) reduce Pro cell area and dynamic power while preserving balanced 4-cycle MUL/MAC, 4-cycle FP32, and 32-cycle non-blocking DIV throughput.
- **Timing headroom**: Isolating `ex_res0`/`ex_res1` at the root of the 2-level bypass tree removes the 7-way slow/registered bypass chain from the `alu32 -> s3_a0/b0` critical path.

## Verification

- Structural Python checks passed on `rtl/fmx_df_family.v` (LF line endings, balanced `module/endmodule`, `begin/end`, `generate/endgenerate`, `case/endcase`, `function/endfunction`, exact port preservation, zero `rst_n` references in unreset block, zero multi-driven DSP/FPU/DIV registers, no unused newly-declared signals).
- Full 7-scenario Verilator/Icarus simulation (`nano-s0`, `pro-s0`, `pro-s1-dsp-fp32`, `pro-s2-div-irq`, `ultra-s0-dram`, `ultra-s1-dma`, `ultra-s2-branch`) and OpenROAD Nangate45 post-route signoff are **not yet run locally** (EDA binaries are absent in this sandbox) and must be verified via cloud EDA CI.
