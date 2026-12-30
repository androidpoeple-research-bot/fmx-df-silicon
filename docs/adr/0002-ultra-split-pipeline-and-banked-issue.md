# ADR-0002: FMX-Ultra Split L1 Stage, 8+8 Banked Dual-Issue Arbiter, and Pro Timing Audit

- **Status**: Accepted
- **Date**: 2026-12-30
- **Related**: [ADR-0001](0001-fmx-df-three-tier-architecture.md), PR #3 (`bba4e8b`)

## Context

Under ADR-0001, `fmx_ultra` (`WIN_SLOTS=16`, `ENABLE_DSP_FPU=1`, `ENABLE_L1_DMA=1`) hit a flattened CMOS2 longest topological path (`ltp`) of **137** levels because Stage 1 chained 16-slot priority arbitration, secondary 16-slot pairing, Early AGU, bounds checking, and 4-way 64B L1 tag lookup + data muxing in a single cycle.

PR #3 (`bba4e8b`) resolved the `fmx_ultra` wall; this ADR records those verified results alongside a follow-up CMOS2 timing audit of `fmx_nano` and `fmx_pro` (`WIN_SLOTS=8`).

## Decision (PR #3 — FMX-Ultra)

1. **Stage 1A / 1B L1 Tag-Lookup Split**: Registered the Early AGU load metadata (`l1q_v`, `l1q_addr`, `l1q_rd`, `l1q_oob`) at the end of Stage 1A and moved the 4-way L1 tag comparison, hit retire, and miss/prefetch launch into Stage 1B.
2. **8+8 Banked Dual-Issue Arbiter**: Partitioned the 16-slot issue window into Bank 0 (`0..7`) and Bank 1 (`8..15`). Issue slot 0 selects from Bank 0 (falling back to Bank 1), while issue slot 1 scans Bank 1 for a pairable ALU instruction via `can_pair`, decoupling the two priority encoders and halving the scan fan-in.

### Verified FMX-Ultra Outcomes (PR #3)

| Metric | Before PR #3 | After PR #3 (`bba4e8b`) | Delta |
| :--- | :--- | :--- | :--- |
| CMOS2 `ltp -noff` | `137` | `84` | `-53` levels (`-38.7%`) |
| Nangate45 cell area | `143,511.79 um^2` | `137,551.79 um^2` | `-5,960.00 um^2` (`-4.2%`) |
| Branch scenario (`TIER=2 SCEN=2`) IPC | `1.408` | `1.481` (`135` cycles, `Mispr=7`, `OOB=0`) | `+0.073` (`+5.2%`) |
| DMA ping-pong (`TIER=2 SCEN=1`) IPC | — | `1.600` (`125` cycles, `OOB=0`) | Verified |
| DRAM burst (`TIER=2 SCEN=0`) IPC | — | `0.322` (`622` cycles, `OOB=0`) | Verified |

## Follow-Up Audit: FMX-Nano and FMX-Pro (CMOS2)

Synthesized at `bba4e8b` using Yosys 0.23 (`synth -top <top> -flatten -noabc; abc -fast -exe berkeley-abc -g cmos2; stat; ltp -noff`):

| Tier | Total Cells | `ltp -noff` | Critical Path (`start -> mid -> end`) |
| :--- | :--- | :--- | :--- |
| **`fmx_nano`** | `61,526` | `90` | `\u_core.s3_op0 [2]` -> `\u_core.iss0_inst[26]` (lvl 38) -> `\u_core.slot_valid[7]` |
| **`fmx_pro`** | `104,104` | `91` | `\u_core.s3_op0 [2]` -> `\u_core.iss0_inst[26]` (lvl 39) -> `\u_core.slot_valid[7]` |

### Per-Unit Cone Depths in `fmx_pro` (CMOS2)

Parsing the flattened post-ABC netlist confirms that the **8-slot arbiter + in-flight hazard check is the sole critical path**, and every DSP/FPU/DIV/ALU/RF/bypass path is at least **23 gate levels shallower**:

| Cone / Target Register Group | Max `ltp` | Start Signal | Classification |
| :--- | :--- | :--- | :--- |
| `slot_valid` / `reg_ready` | `91` | `s3_op0[2]` | Arbiter + hazard check |
| `s2_*_1` (slot 1 dispatch) | `86` | `s3_op0[3]` | Arbiter + `can_pair` scan |
| `trap_oob` | `82` | `s3_op0[3]` | Arbiter + Early AGU bounds |
| `bus_req_valid` / `rd` / `addr` | `77` | `s3_op0[3]` | Arbiter + Early AGU |
| `fpu_s1_mant_sum[23]` | `68` | `s3_b0[29]` | FP32 FADD align + add |
| `fpu_s1_p1[31]` (`p0=50`, `p2=50`) | `55` | `s3_a0[8]` | FP32 FMUL 24x8 partial prod |
| `mul_p1[31]` (`p0=50`, `p2=44`, `p3=38`) | `53` | `s3_a0[8]` | INT MUL/MAC 8-bit partial prod |
| `fpu_s2_prod[47]` | `45` | `fpu_s1_p1[0]` | FP32 FMUL partial-prod sum |
| `s3_a0/b0/acc0/a1/b1[31]` | `40` | `s3_op0[1]` | RF + full bypass network |
| `s4_res0[31]` / `s4_res1[31]` | `36` | `s3_op0[1]` / `s3_op1[2]` | Dual ALU + 1-cyc ROL |
| `rf[31][0]` | `35` | `s4_rd0[3]` | RF writeback |
| `mul_s3_res[31]` / `s4_oob0` | `29` | `mul_s2_acc[17]` / `s3_a0[0]` | MUL/MAC final / store bounds |
| `div_rem[23]` (`quot=17`, `done=17`) | `24` | `div_divisor[3]` | Radix-2 DIV step |
| `fpu_s3_res[30]` | `17` | `fpu_s2_exp[1]` | FP32 normalize |

`ENABLE_DSP_FPU=1` adds only **1 gate level** on the critical path (`90 -> 91`) via `div_inflight` gating `unit_ok` inside `slot_ready[g]`.

### Rejected Non-Arbiter Experiment

Replacing the dual 8-bit FP32 exponent subtractors and coupled mantissa compare with a single 9-bit signed difference (`fa_ediff_raw`) preserved exact simulation behavior across all 7 scenarios (`Retired=200`, `OOB=0`) but regressed CMOS2 mapping (`104,104 -> 104,138` cells; `fpu_s1_mant_sum 68 -> 73` levels under `abc -fast -g cmos2`). The RTL change was reverted; `rtl/fmx_df_family.v` remains unchanged at `bba4e8b`.

## Consequences

- `fmx_ultra` is now faster in combinational depth (`ltp = 84`) than both `fmx_nano` (`90`) and `fmx_pro` (`91`).
- Optimizing DSP/FPU/DIV/ALU/RF paths alone cannot reduce `fmx_pro` `ltp` below `77–91`. Closing the remaining gap on `fmx_nano` and `fmx_pro` requires extending banked issue arbitration (e.g., 4+4 split-bank) to `WIN_SLOTS=8`.
