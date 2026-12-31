# ADR-0003: Reset-Tree Fanout Reduction, Ultra Parallel Tree Arbiter, and Stage-1 Critical-Path Decoupling

- **Status**: Proposed (pending cloud EDA / OpenROAD post-route signoff)
- **Date**: 2026-12-31
- **Related**: [ADR-0001](0001-fmx-df-three-tier-architecture.md), [ADR-0002](0002-ultra-split-pipeline-and-banked-issue.md), OpenROAD Nangate45 Run `52830531195`

## Context

In OpenROAD Nangate45 post-route signoff (Run `52830531195`, baseline commit `4a0abb7`):

- `fmx_nano`: **501.0 MHz** (`+3.9 ps` slack)
- `fmx_pro`: **492.7 MHz** (`-29.7 ps` slack)
- `fmx_ultra`: **493.1 MHz** (`-27.9 ps` slack on 1 single path)

OpenROAD reported massive `rst_n` fanout (`49+` direct loads per buffer stage) because the unified `always @(posedge clk or negedge rst_n)` block asynchronously reset every bit of pure data-storage arrays (`l1_data[0:63]`, `l1_tag[0:3]`, `slot_inst`, `slot_pred`, `wg_addr`, `wg_data`, `l1q_addr/rd/oob`, `dma_cur_base/rem_words`, `pf_target_line`), forcing bulky, slower `DFFR_X1` cells and inflating reset-tree routing congestion.

In addition, auditing `rtl/fmx_df_family.v` identified three remaining combinational bottlenecks that are safe to cut with **zero IPC loss** and **zero ISA/port changes**:

1. `fmx_ultra` (`WIN_SLOTS=16`) still used linear 8-stage `for` loops for Bank-1 selection, Bank-1 `can_pair` scanning, and free-slot selection (`f0_idx`, `f1_idx`), while `WIN_SLOTS=8` (`fmx_nano`/`fmx_pro`) already used 3-level parallel binary trees.
2. On `fmx_nano` / `fmx_pro` (`ENABLE_L1_DMA=0`), `reg_ready[iss0_inst[27:23]] <= 1'b0` sat inside the `else` branch of `else if (early_oob)`, placing the 16-bit Early AGU adder and `arena_limit` comparator on the `reg_ready` write cone even though `early_oob` raises a fatal `trap_oob`.
3. `retired_cnt` used a serial blocking accumulator (`ret_inc`) with the late-arriving `l1_hit` signal summed 2nd out of 8, rippling through 6 subsequent `+ 3'd1` adders before the 32-bit `retired_cnt` adder.

## Decision

1. **Split Reset vs. Unreset Sequential Blocks (`DFFR_X1` -> `DFF_X1`)**:
   - Move pure data-storage arrays into a dedicated `always @(posedge clk)` block with **no `rst_n` dependency**:
     - `slot_inst[0:WIN_SLOTS-1]` (256 FFs Nano/Pro, 512 FFs Ultra) — strictly guarded by async-reset `slot_valid[k]`
     - `slot_pred[0:WIN_SLOTS-1]` (8 FFs Nano/Pro, 16 FFs Ultra) — strictly guarded by async-reset `slot_valid[k]`
     - `wg_addr[0:3]`, `wg_data[0:3]` (192 FFs all tiers) — strictly guarded by async-reset `wg_valid[k]`
     - `l1_tag[0:3]` (48 FFs Ultra) — strictly guarded by async-reset `l1_valid[k]`
     - `l1_data[0:63]` (2,048 FFs Ultra) — strictly guarded by async-reset `l1_valid[k]`
     - `l1q_addr`, `l1q_rd`, `l1q_oob` (22 FFs Ultra) — strictly guarded by async-reset `l1q_v`
     - `dma_cur_base`, `dma_rem_words` (22 FFs Ultra) — strictly guarded by async-reset `dma_busy`
     - `pf_target_line` (12 FFs Ultra) — strictly guarded by async-reset `pf_pending`
   - **Async-reset `rf[0:31]` is intentionally preserved**: `tb/tb_fmx_family.v` reads `rf[31]` as a zero base register for `OP_LOAD`, `OP_STORE`, and `OP_BNE`, and executes `OP_ADDI` on uninitialized `rf[b+0]` / `rf[b+1]` immediately after reset.
   - Net `rst_n` load reduction (flip-flops converted from `DFFR_X1` to `DFF_X1`):
     - `fmx_nano` / `fmx_pro`: **-456** `rst_n` loads
     - `fmx_ultra`: **-2,872** `rst_n` loads

2. **Parallel 3-Level Binary Trees for `fmx_ultra` (`WIN_SLOTS=16`)**:
   - Extended `gen_pair_pre` from `8` to `WIN_SLOTS`.
   - Replaced all five linear `for (s = ...)` priority loops in `WIN_SLOTS=16` (`b1`, `u1_cand`/`iss1`, `f0`, `f1`) with 3-level parallel binary trees inside `generate if (WIN_SLOTS == 16)` / `else` blocks, removing the old `can_pair` function and eliminating elaboration-time muxing between 8-slot and 16-slot arbiters.
   - Selection priority is bit-for-bit identical (lowest ready slot in Bank 0, fallback Bank 1; lowest pairable ready slot in Bank 1).

3. **Hoist Shared Readiness Wires & Decouple `reg_ready` from `early_oob`**:
   - Hoisted `bus_can_issue = !bus_req_valid || bus_req_ready` and `issue_global_ok = !irq_stall && !branch_flush` above `gen_rdy` (eliminating redundant per-slot recomputation and the duplicate `bus_can_issue` declaration).
   - Moved `reg_ready[iss0_inst[27:23]] <= 1'b0` out of the `else` branch of `else if (early_oob)` on `ENABLE_L1_DMA=0`, matching the `ENABLE_L1_DMA=1` branch. When `early_oob` asserts, `trap_oob <= 1'b1` halts the core on the same clock edge, so clearing `reg_ready[rd]` has zero architectural effect.

4. **Balanced Parallel `retired_cnt` Adder Tree (`ret_inc_w`)**:
   - Replaced the serial blocking `ret_inc` accumulation chain with a 3-level balanced adder tree (`ret_grp_a..d` -> `ret_sum_e/l` -> `ret_inc_w[3:0]`), placing late-arriving `ret_l1_hit` and `ret_ld_resp` together at the top of the tree instead of rippling through six subsequent `+ 3'd1` stages.

## Expected Impact (Pending Cloud OpenROAD Signoff)

| Optimization | Affected Tiers | Expected Effect |
| :--- | :--- | :--- |
| Unreset data-storage arrays (`DFFR_X1` -> `DFF_X1`) | All (`-456` Nano/Pro, `-2,872` Ultra FFs) | Smaller cell area, lower `rst_n` buffer tree congestion, faster Q delay on `slot_inst` / `l1_data` |
| 3-level parallel trees for `WIN_SLOTS=16` | `fmx_ultra` | Eliminates 8-stage linear priority chain in Stage 1A arbiter & free-slot picker |
| Decouple `reg_ready` from `early_oob` | `fmx_nano`, `fmx_pro` | Removes 16-bit AGU add + `arena_limit` compare from `reg_ready` write path |
| Balanced `ret_inc_w` tree | All (largest win on `fmx_ultra`) | Cuts serial carry chain from `l1_hit` / `bus_resp_valid` into 32-bit `retired_cnt` |
| Target post-route Nangate45 Fmax | All | Move from ~493–501 MHz toward 550–600+ MHz (to be confirmed by OpenROAD PnR run) |

## Verification

- Static Python structural checks passed on `rtl/fmx_df_family.v` (LF endings, balanced `begin/end`, `generate/endgenerate`, `case/endcase`, `function/endfunction`, exact module/port preservation, zero `rst_n` references in unreset `always @(posedge clk)`, zero multi-driven signals, `rf[0:31]` async reset preserved).
- Full 7-scenario Verilator/Icarus simulation (`Retired=200`, `OOB=0`) and OpenROAD Nangate45 post-route signoff are **not yet run locally** (EDA binaries are absent in this sandbox) and must be executed via cloud EDA CI after opening the PR.
