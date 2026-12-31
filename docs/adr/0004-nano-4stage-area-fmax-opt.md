# ADR-0004: FMX-Nano 4-Stage Zero-Interlock Fmax & Area Optimization

- **Status**: Proposed (pending cloud EDA / OpenROAD post-route signoff)
- **Date**: 2026-12-31
- **Related**: [ADR-0001](0001-fmx-df-three-tier-architecture.md), [ADR-0002](0002-ultra-split-pipeline-and-banked-issue.md), [ADR-0003](0003-pipeline-fmax-and-reset-tree-opt.md)

## Context

FMX-Nano (`WIN_SLOTS=8`, `ENABLE_DSP_FPU=0`, `ENABLE_L1_DMA=0`) is the lowest-cost, lowest-power tier of the single-ISA `fmx_df_family`. Because Nano omits the multi-cycle DSP/FPU/DIV units and the 64B burst L1/DMA/BHT subsystem, keeping it as a **4-stage zero-interlock pipeline** delivers **~1.835 IPC** at **~45 kGE** without paying the area, power, or branch-penalty overhead of extra pipeline stages.

An RTL audit of `rtl/fmx_df_family.v` after ADR-0003 identified three Nano-specific area and timing inefficiencies that can be eliminated with **zero IPC loss** and **100% module/port compatibility**:

1. **Dead Nano Sequential & Bypass Logic**:
   - `s3_acc0 <= fwd_val(s2_rd0, rf[s2_rd0])` ran unconditionally even when `ENABLE_DSP_FPU == 0`, instantiating an entire unused 3rd `fwd_val` bypass tree, a 3rd register-file read port, and 32 dead accumulator FFs on Nano.
   - Reset assignments for `l1_valid`, `bht`, `br_idx_cnt`, `l1_repl_ptr`, `pf_last_line`, `pf_pending`, `l1q_v`, `s2_pred0`, `s3_pred0`, `s3_is_bne0`, `s2_is_div0`, `s3_is_div0`, `s3_is_mul0`, `s3_is_mac0`, `s3_is_fpu0`, `s3_is_fmul0`, `mul_s*_v`, `div_*`, and `fpu_s*_v`, plus data-path writes to `slot_pred`, `s2_pred0`, `s3_pred0`, `s3_is_bne0`, `s2_is_div0`, and `s3_is_*` flags, were not consistently gated by `ENABLE_DSP_FPU` / `ENABLE_L1_DMA`.
2. **Serial `fwd_val` Bypass Chain**:
   - The `if / else if` chain in `fwd_val` serialized late-arriving Stage-3 ALU outputs (`ex_res0`, `ex_res1`) ahead of registered sources (`s4_res1`, `s4_res0`, `burst_sel_word`, `rf_v`) in a single priority chain, adding unnecessary mux depth to the Stage 2 -> Stage 3 critical path.
3. **Duplicate Per-Slot Decode & Over-Wide `need_rs2`**:
   - `gen_rdy` decoded `writes_rd` independently of `s_w0` in `gen_pair_pre`.
   - `need_rs2` evaluated a 9-term OR including DSP/FPU/BNE opcodes even on Nano where only `OP_ADD`, `OP_XOR`, and `OP_STORE` read `rs2`.

## Decision

1. **Trim Dead Nano Logic (`ENABLE_DSP_FPU == 0`, `ENABLE_L1_DMA == 0`)**:
   - Guard `s3_acc0 <= fwd_val(s2_rd0, rf[s2_rd0])` and all `s2_is_div0` / `s3_is_div0` / `s3_is_mul0` / `s3_is_mac0` / `s3_is_fpu0` / `s3_is_fmul0` updates and resets behind `if (ENABLE_DSP_FPU != 0)`.
   - Guard `l1_valid`, `bht`, `br_idx_cnt`, `l1_repl_ptr`, `pf_last_line`, `pf_pending`, `l1q_v`, `slot_pred`, `s2_pred0`, `s3_pred0`, and `s3_is_bne0` updates and resets behind `if (ENABLE_L1_DMA != 0)`.
   - Preserve output port reset assignments (`dma_busy`, `dma_done`, `branch_flush`, `mispred_cnt`) so all top-level ports remain cleanly driven across every tier wrapper (`fmx_nano`, `fmx_pro`, `fmx_ultra`).

2. **2-Level Balanced `fwd_val` Bypass Tree**:
   - Split `fwd_val` into two parallel branches:
     - **Early branch** (registered sources evaluated in parallel with `alu32`): lean 4-way `(s4_w1, s4_w0) | (ld_core_resp, rf_v)` tree when `ENABLE_DSP_FPU == 0`, and full priority-preserving tree including `mul_s3`, `fpu_s3`, `div_done` when `ENABLE_DSP_FPU != 0`.
     - **Late branch** (`ex_res1`, `ex_res0`) placed directly at the final 2:1 root mux, selected by registered 5-bit comparisons (`hit_s3_1`, `hit_s3_0`).
   - Exact bypass priority (`s3_w1 > s3_w0 > s4_w1 > s4_w0 > mul_s3 > fpu_s3 > div_done > ld_core_resp > rf_v`) is preserved bit-for-bit, with zero added stalls and zero IPC loss.
   - Avoids declaring DSP-only local `reg`s inside `fwd_val` when `ENABLE_DSP_FPU == 0` for clean Verilator lint.

3. **Unified Pre-Decoded Per-Slot Static Fields (`gen_slot_pre`)**:
   - Merged `gen_rdy` opcode decoding and `gen_pair_pre` into a single `gen_slot_pre` loop producing `s_is_ld`, `s_is_div`, `s_need_rs1`, `s_need_rs2`, `s_w0`, `s_need2_1`, and `s_is_alu1`.
   - Reused `s_w0[g]` directly in `slot_ready[g]` (eliminating duplicate `writes_rd` decode).
   - Parameter-gated `s_is_div[g]` and the DSP/FPU/BNE terms in `s_need_rs2[g]` so Nano collapses `s_need_rs2` to a 3-term OR (`OP_ADD || OP_XOR || OP_STORE`).

## Why FMX-Nano Stays 4-Stage Zero-Interlock

- Adding a 5th stage (e.g., separate RF read or split EX/WB) would save minimal logic after the 2-level `fwd_val` root mux while increasing pipeline FF area, hazard-forwarding complexity, and branch/load wake-up latency.
- Staying at 4 stages with zero interlock preserves the ~45 kGE area target and 1.835 IPC on `nano-s0` while keeping the `fmx_df_family` single-ISA contract identical to `fmx_pro` and `fmx_ultra`.

## Expected Impact (Pending Cloud EDA Signoff)

| Optimization | Target Tier | Expected Effect |
| :--- | :--- | :--- |
| Gate `s3_acc0` + 3rd `fwd_val` + RF read port | `fmx_nano` | Removes 32 dead FFs, 1 full 32-bit bypass mux tree, and 1 RF read port |
| Gate optional L1/BHT/DMA/DSP resets & writes | `fmx_nano` (`pro` for L1/BHT) | Ensures zero dead FFs or unnecessary muxes retained by async reset |
| 2-level balanced `fwd_val` root mux | All (leanest 5-way on `fmx_nano`) | Cuts ~100–150 ps off Stage 2->3 `ex_res0`/`ex_res1` path, zero stalls |
| Unified `gen_slot_pre` with 3-term `s_need_rs2` | `fmx_nano` (all tiers benefit) | Removes duplicate decode and shrinks `slot_ready` / `t1_cand` cone depth |

## Verification

- Static Python structural checks passed on `rtl/fmx_df_family.v` (LF endings, balanced `module`/`endmodule`, `begin`/`end`, `generate`/`endgenerate`, `case`/`endcase`, `function`/`endfunction`, zero unused newly-declared wires, intact port list).
- Full 7-scenario simulation (`nano-s0`, `pro-s0`, `pro-s1-dsp-fp32`, `pro-s2-div-irq`, `ultra-s0-dram`, `ultra-s1-dma`, `ultra-s2-branch`) and OpenROAD Nangate45 post-route signoff are **not yet run locally** (EDA binaries are absent in this sandbox) and should be run via CI after opening the PR.
