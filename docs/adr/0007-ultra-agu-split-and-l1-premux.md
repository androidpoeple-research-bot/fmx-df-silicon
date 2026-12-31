# ADR-0007: Decoupled Stage-1B Load AGU and Parallel 4-Way L1 Word Pre-Mux for FMX-Ultra

- **Status**: Proposed (pending cloud EDA / OpenROAD Nangate45 buffered STA signoff)
- **Date**: 2026-12-31
- **Related**: [ADR-0001](0001-fmx-df-three-tier-architecture.md), [ADR-0002](0002-ultra-split-pipeline-and-banked-issue.md), [ADR-0003](0003-pipeline-fmax-and-reset-tree-opt.md), [ADR-0006](0006-ultra-wakeup-select-5stage.md)

## Context

On `origin/main` (`8ede8c7`), Nangate45 buffered STA shows:

| Tier | Fmax | Area |
| :--- | :--- | :--- |
| `fmx_nano` | `820.8 MHz` | `48,735 um2` |
| `fmx_pro` | `801.6 MHz` | `77,022 um2` |
| `fmx_ultra` | `790.1 MHz` | `124,068 um2` |

`fmx_ultra` (`WIN_SLOTS=16`, `ENABLE_L1_DMA=1`) trails Nano and Pro due to three remaining combinational paths:

1. **Stage 1A Arbiter -> Early AGU**: `Arbiter -> 16:1 iss0_inst mux -> 32:1 RF read -> 16-bit early_addr adder -> 16-bit early_oob comparator` all execute in a single cycle.
2. **Serial L1 Tag -> 64:1 Data Mux**: `l1_hit_way` feeds `l1_data[{l1_hit_way, l1q_addr[3:0]}]`, placing the 12-bit tag comparator in series ahead of a 64:1 32-bit word mux.
3. **External `bus_req_ready` / `l1q_stall` into 16-Slot `slot_ready`**: `bus_ok` previously gated all 16 slots on `bus_can_issue = !bus_req_valid || bus_req_ready`, coupling bus backpressure into the entire wakeup-select arbiter.

## Decision

Keep all changes strictly gated by `DEEP_ULTRA_PIPE = (ENABLE_L1_DMA != 0)` so `fmx_nano` and `fmx_pro` remain 100% identical in behavior, cycle counts, area, and Fmax:

1. **Decouple Load Dispatch into Stage 1A (Issue) -> Stage 1B (Registered AGU `l1a_*`) -> Stage 1C (Registered Tag/Fwd/L1 Hit `l1q_*`)**:
   - **Stage 1A**: Only latches `l1a_v <= 1'b1`, `l1a_agu_done <= 1'b0`, and unreset payload `l1a_rs1`, `l1a_imm`, `l1a_rd`. Zero RF read, zero adder, zero comparator, and zero dependency on `l1q_stall` or `bus_req_ready`.
   - **Stage 1B**: Computes `l1a_addr_comb = rf[l1a_rs1][15:0] + {3'd0, l1a_imm}` and `l1a_oob_comb = (l1a_addr_comb >= arena_limit)`. When `!l1q_stall`, advances directly into `l1q_*` and clears `l1a_v`. When `l1q_stall && !l1a_agu_done`, parks the computed address/OOB in unreset `l1a_addr_q`/`l1a_oob_q` and sets `l1a_agu_done <= 1'b1`. Reading `rf[l1a_rs1]` unconditionally on cycle `T+1` guarantees 100% WAR-hazard safety against any concurrent or younger writer.
   - **Reset Tree Hygiene**: Only the 2 control bits (`l1a_v`, `l1a_agu_done`) are in the async-reset block; `l1a_rs1`, `l1a_imm`, `l1a_rd`, `l1a_addr_q`, and `l1a_oob_q` reside in the unreset `always @(posedge clk)` block.
   - **Non-Blocking Backpressure**: `bus_ok` in `gen_rdy` checks `!l1a_v` on Ultra (and `bus_can_issue` on Nano/Pro), completely removing `bus_req_ready` and `l1q_stall` from Stage 1A while letting non-load instructions continue issuing freely.

2. **Parallel 4-Way L1 Word Pre-Mux + One-Hot 4:1 Root Mux (Stage 1C)**:
   - Replace the serial `l1_hit_way` loop + `l1_data[{l1_hit_way, l1q_addr[3:0]}]` with four parallel 16:1 per-way word reads (`l1_way_word0..3`) driven directly by registered `l1q_addr[3:0]`, four parallel 12-bit tag comparators (`l1_way_hit[3:0]`), and a single 4:1 root mux (`l1_hit_data`, highest-way priority matching original loop semantics).

3. **Nano/Pro Zero-Change Guarantee**:
   - `early_addr` / `early_oob` stay active exclusively when `!DEEP_ULTRA_PIPE`.
   - `bus_ok` stays `!slot_is_load[g] || bus_can_issue` on Nano/Pro.

## Hazard & Deadlock Verification Checklist

- **RAW**: `slot_ready` checks `reg_ready[rs1_g]` and `!alu_inflight[rs1_g]` before load issue; `reg_ready[rd]` clears immediately at Stage 1A dispatch and sets on Stage 1C hit/fwd or `bus_resp_valid`.
- **WAR**: Unconditional `T+1` capture of `l1a_addr_q`/`l1a_oob_q` guarantees `rf[l1a_rs1]` is read 2+ cycles before any paired `iss1` or younger instruction reaches Stage 4 WB.
- **Overwrite / Drop**: `slot_ready` enforces `!l1a_v` before Stage 1A accepts another load; Stage 1B only writes `l1q_*` when `!l1q_stall`, at which point Stage 1C is guaranteed to drain.
- **Branch Flush**: Stage 1B and Stage 1C run unconditionally (not gated by `!br_mispred`), matching non-speculative load semantics.

## Verification

- Static Python structural checks passed on `rtl/fmx_df_family.v` (LF line endings, balanced `module`/`endmodule`, `begin`/`end`, `generate`/`endgenerate`, `case`/`endcase`, `function`/`endfunction`, all newly declared signals referenced, zero removed/renamed module ports).
- Pending cloud CI: Verilator lint/sim across all 7 scenarios (`Retired=200`, `OOB=0`, `IRQs=10` on `pro-s2-div-irq`, `Mispr=7` on `ultra-s2-branch`) and Nangate45 buffered STA signoff.
