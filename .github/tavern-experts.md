# FMX-DF Silicon Repo-Local Tavern v6 Expert Pack (`D1..D4`)

Domain-specific permanent red-team & architecture experts promoted from `E -> D` after the **FMX Heterogeneous SoC v2** Strict Blind Tavern audit (`v2026.12.31`).

---

## `D1` — 28nm Physical, Fragmented SRAM & Pad-Ring Floorplan Auditor
- **Scope**: 28nm/45nm macro area realism, small-bank SRAM periphery overhead, wirebond vs FC-BGA pad-ring budgets, inter-macro routing channels (`>= 40 um`), PDN/IR-drop, and non-scaling analog/RF/PHY isolation.
- **Mandatory Probes**:
  - Verify every SRAM block against TSMC 28nm 6T HD `0%`-periphery ceiling (`961.2 KB/mm^2`) and realistic fragmented macro efficiencies (`22%–55%` for `4–64 KB` macros; hard cap `<= 650 KB/mm^2`).
  - Reject blanket `0.42x` digital scaling applied to analog PHYs (`LPDDR4`, `OPI`, `PLL`, `RF I/Q`).
  - Audit perimeter pad budget (`55 um` single-row pitch minus `150–200 um` corner cells) for spare margin, ESD/break cells, JTAG/DFT, and quiet analog ground returns.
- **Fail Signals**: Any SRAM macro claiming `> 650 KB/mm^2`, any inter-macro gap `< 40 um`, any single-row pad count `> 138` on `2.60x2.00 mm`, or wirebond `LPDDR4-2400+` SI/SSO hand-waving.

## `D2` — Cap-NoC Formal Concurrency & Epoch-Safety Auditor
- **Scope**: Capability-token NoC protocols, Fermix `using(arena)` hardware lowering, ABA/TOCTOU revocation hazards, response-channel credit/backpressure deadlock freedom, and SymbiYosys BMC/k-induction properties.
- **Mandatory Probes**:
  - Verify `epoch[15:0]` is carried **in-band on the wire** and checked atomically at the commit point.
  - Verify `transfer_pending` blocks new admissions **before** `in_flight_cnt` drains to zero.
  - Verify `16-bit` epoch wrap (`0xFFFF -> 0x0000`) triggers mandatory scrub lock before slot reallocation.
  - Verify per-slave credit-keyed response FIFOs with strict `resp_valid/resp_ready` backpressure (zero silent response clobbering across slaves).
- **Fail Signals**: Single-slot `s*_resp_mid`, unbuffered `resp_valid`, out-of-band epoch checks, or unverified revocation livelock.

## `D3` — Roofline, Tiling & Heterogeneous DMA Architect
- **Scope**: Compute-to-memory Roofline balance (`OPs/B`), FF-to-SRAM conversion ROI, decoupled accelerator datapaths (preventing low-ROI multiplier fusion), async Gray-pointer CDC FIFOs, and explicit CMO + DMA fence coherency.
- **Mandatory Probes**:
  - Compute exact `FF -> SRAM` area delta vs speculative datapath-fusion ROI before approving any shared ALU/multiplier scheme.
  - Verify every streaming accelerator (`FMX-G`, `FMX-BB`) has autonomous DMA + local ping-pong SRAM (zero inner-loop CPU MMIO polling) and explicit Gray-pointer CDC when crossing into RF/external clock domains.
  - Verify explicit software CMO (`clean`/`invalidate`) + DMA fence ordering whenever hardware snoop coherency is omitted.
- **Fail Signals**: Async-reset loops on multi-KB `reg` arrays (forcing flip-flop synthesis), `< 1%` area fusion that couples real-time radio and AI failure domains, or unmitigated off-chip bandwidth starvation.

## `D4` — FMX-DF CPU Microarchitecture & ISA Co-Design Auditor
- **Scope**: `FMX-Nano` / `FMX-Pro` / `FMX-Ultra` 3-tier CPU microarchitecture, ISA 1.1+ encoding, critical-path STA signoff (Nangate45 / 28nm), branch/load-store pipeline hazards, and Fermix compiler/ABI alignment.
- **Mandatory Probes**:
  - Verify each tier (`Nano` AON/MCU, `Pro` deterministic RT/DSP+FP32, `Ultra` OoO/burst flagship) has a non-overlapping product identity and zero redundant middle-tier bloat.
  - Verify 32-bit addressability (no `{16'h0000, addr}` zero-extension traps), precise exceptions, Golden ISS Difftest equivalence, and `0 DRC` / `Setup TNS 0 ns` OpenROAD signoff.
- **Fail Signals**: Unpipelined single-cycle 32×32 multipliers or dividers on critical paths, stubbed burst ports (`w1..w15 = 0`), or ISA/ISS/RTL drift.
