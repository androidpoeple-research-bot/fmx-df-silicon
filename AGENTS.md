# AGENTS.md — FMX-DF Silicon Execution Contract

This repository holds the unified single-ISA lightweight dataflow processor family (`FMX-Nano`, `FMX-Pro`, `FMX-Ultra`) and its cloud EDA verification pipeline.

## Repository Map

- `rtl/fmx_df_family.v` — Parameterized unified RTL (`fmx_df_family`) with concrete tier wrappers (`fmx_nano`, `fmx_pro`, `fmx_ultra`).
- `tb/tb_fmx_family.v` — Unified contract testbench covering all 7 architectural scenarios with exact `$dumpoff` active-window capture.
- `scripts/vcd_toggle.py` — Zero-dependency active-window VCD toggle counter.
- `scripts/verify_gates.py` — Fail-closed deterministic gate checker (repo hygiene, supply-chain SHA pinning, simulation contracts, and synthesis monotonic ratchets).
- `docs/adr/` — Architecture Decision Records (record major microarchitectural or ISA changes here before large refactors).
- `.github/workflows/repo-gates.yml` — Fast (<20s) governance, hygiene, and Verilator lint gate on every push and PR.
- `.github/workflows/eda-sim.yml` — 10-way parallel Verilator FST + Icarus toggle + Yosys CMOS2/Nangate45 synthesis matrix.

## Engineering Rules (Fail-Closed)

1. **Mechanical Gates Over Promises**: Run `python3 scripts/verify_gates.py --hygiene` before every commit. Never weaken assertions, drop scenarios, or relax monotonic ratchets in `scripts/verify_gates.py` to make CI pass.
2. **Contract-Boundary Testing**: Organize testbench scenarios by architectural tier and contract boundary (`Nano` scratchpad, `Pro` DSP/FP32 & DIV/IRQ, `Ultra` DRAM burst, DMA ping-pong, branch mispredict). Never append ad-hoc PR-narrative test files.
3. **Branch & PR Hygiene**: Never push directly to `main`. Branch from latest `origin/main`, use English Conventional Commits titles, and keep code/gate PRs separate from documentation-only PRs.
4. **Supply-Chain Pinning**: Every third-party GitHub Action in `.github/workflows/*.yml` MUST be pinned to a full 40-character commit SHA and declare minimal `permissions: { contents: read }`.
5. **Repo Hygiene**: Enforce LF line endings (`.gitattributes`). Do not create root `TODO.md` files.

## Quick Verification Commands

```bash
# Fast local hygiene, Python syntax, and supply-chain gate
python3 scripts/verify_gates.py --hygiene

# Trigger full cloud EDA matrix (Verilator FST + Yosys CMOS2/Nangate45)
gh workflow run eda-sim.yml -R androidpoeple-research-bot/fmx-df-silicon
```
