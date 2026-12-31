# ADR-0006: Tier-Differentiated Wakeup Pre-Decode and 5-Stage Registered Bypass for FMX-Ultra

- **Status**: Proposed (pending cloud EDA / OpenROAD post-route signoff)
- **Date**: 2026-12-31
- **Related**: [ADR-0001](0001-fmx-df-three-tier-architecture.md), [ADR-0002](0002-ultra-split-pipeline-and-banked-issue.md), [ADR-0003](0003-pipeline-fmax-and-reset-tree-opt.md)

## Context

Following PR #15, `fmx_ultra` (`WIN_SLOTS=16`, `ENABLE_L1_DMA=1`) hits a `781.9 MHz` ceiling dominated by two combinational cones:

1. **16-Slot Wakeup-to-Select Arbiter**: Every cycle, `gen_rdy` and `gen_pair_pre` combinationally decoded `slot_inst[g][31:28]` into `need_rs1`, `need_rs2`, `writes_rd`, `is_load`, `is_div`, `s_w0`, `s_need2_1`, and `s_is_alu1` across all 16 slots ahead of the 3-level parallel binary tree arbiters.
2. **EX-to-EX Combinational ALU Bypass**: `fwd_val` forwarded combinational `ex_res0`/`ex_res1` directly from Stage-3 ALU/barrel-shifter outputs into Stage-2 operand registers.

Meanwhile, `fmx_nano` and `fmx_pro` (`ENABLE_L1_DMA=0`) benefit from keeping their 4-stage zero-interlock pipeline (preserving `1.835 IPC`) while tightening `fwd_val` depth.

## Decision

Introduce `localparam DEEP_ULTRA_PIPE = (ENABLE_L1_DMA != 0);` in `rtl/fmx_df_family.v` to apply tier-differentiated optimizations with zero module-port or ISA changes:

1. **Fetch-Write-Time Pre-Decoded Wakeup Attributes (All Tiers, Unreset `DFF_X1`)**:
   - Decode `f0_op = fetch_inst0[31:28]` and `f1_op = fetch_inst1[31:28]` once at dispatch-window write time in the unreset `always @(posedge clk)` block, storing 8 static 1-bit arrays per slot: `slot_need_rs1`, `slot_need_rs2`, `slot_writes_rd`, `slot_is_load`, `slot_is_div`, `slot_is_mac`, `slot_need2_1`, `slot_is_alu1`.
   - Removes combinational opcode decoding from `gen_rdy` and deletes `gen_pair_pre` (`s_w0`, `s_need2_1`, `s_is_alu1`).

2. **5-Stage Registered EX->WB Bypass (`DEEP_ULTRA_PIPE != 0`) & Balanced 2-Level `fwd_val`**:
   - Rework `fwd_val` into a balanced 2-level priority mux (`hit_ex` / `hit_s4` / `hit_long` -> final merge).
   - **Nano/Pro (`DEEP_ULTRA_PIPE == 0`)**: retains combinational `ex_res0`/`ex_res1` bypass for zero-interlock `1.835 IPC` with shallower mux logic.
   - **Ultra (`DEEP_ULTRA_PIPE != 0`)**: gates off `ex_res0`/`ex_res1` via `!DEEP_ULTRA_PIPE` and adds a 1-cycle `ex_haz` interlock on `s2_inf_mask` for `rs1`, `rs2`, and `slot_is_mac && s2_inf_mask[rd]`, ensuring `fwd_val` reads 100% registered bypass sources.

3. **Registered Stage-1B Store-to-Load Forwarding + Write-Gate Race Fix**:
   - Compute `wg_l1q_fwd_hit` / `wg_l1q_fwd_data` in Stage 1B (`l1q_*`) from registered `s4_st_v` and `wg[0..3]` (newest-first).
   - Retire forwarded loads immediately in Stage 1B, include `wg_l1q_fwd_hit` in `ret_l1_hit`, exclude it from `l1q_miss_req`, and suppress `pf_target_line` updates on ST->LD forwards.
   - Unify Write-Gate drain and enqueue using `wg_draining = wg_valid[0] && bus_st_ready` and `s4_st_v` in both the reset (`wg_valid`) and unreset (`wg_addr`/`wg_data`) blocks so simultaneous drain+enqueue shifts cleanly with zero bubbles or dropped stores.

4. **Fast Branch Recovery**:
   - Remove redundant `!branch_flush` from `issue_global_ok` (`br_mispred` already gates Stage 1A and `fetch_ready`).

## Expected Impact (Pending Cloud EDA Signoff)

| Tier | Pipeline | Key Change | Target |
| :--- | :--- | :--- | :--- |
| `fmx_nano` / `fmx_pro` | 4-stage (0-interlock) | Pre-decoded slot wakeup + balanced 2-level `fwd_val` + WG race fix | Preserve `1.835 IPC` |
| `fmx_ultra` | 5-stage (registered bypass) | + `ex_haz` removing `ex_res*` bypass + S1B ST->LD forward + fast branch recovery | `781.9 MHz` -> `850–900+ MHz`, `< 100 kGE` |

## Verification

- Static Python structural checks passed on `rtl/fmx_df_family.v` (LF line endings, balanced `module`/`endmodule`, `begin`/`end`, `generate`/`endgenerate`, `case`/`endcase`, `function`/`endfunction`, zero unused newly-declared signals, full port compatibility).
- Full Verilator lint/sim, Icarus toggle capture, and Yosys/OpenROAD post-route timing signoff are pending cloud EDA CI execution.
