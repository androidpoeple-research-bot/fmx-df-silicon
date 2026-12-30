# AGENTS.md — FMX-DF Silicon

Unified single-ISA lightweight dataflow processor family (`FMX-Nano`, `FMX-Pro`, `FMX-Ultra`) with cloud EDA simulation and synthesis.

## Repository Map

- `rtl/fmx_df_family.v` — Parameterized unified RTL (`fmx_df_family`) with concrete wrappers (`fmx_nano`, `fmx_pro`, `fmx_ultra`).
- `tb/tb_fmx_family.v` — 7-scenario testbench with exact `$dumpoff` active-window capture.
- `scripts/vcd_toggle.py` — Active-window VCD toggle counter.
- `docs/adr/` — Architecture notes and design decisions.
- `.github/workflows/eda-sim.yml` — 10-way parallel Verilator FST + Icarus toggle + Yosys CMOS2/Nangate45 synthesis workflow.

## Basic Conventions

- Enforce LF line endings (`.gitattributes`).
- Pin third-party GitHub Actions to 40-char commit SHAs with minimal `permissions: { contents: read }`.
- Keep changes on a branch + PR rather than pushing directly to `main`.

## Cloud EDA Commands

```bash
gh workflow run eda-sim.yml -R androidpoeple-research-bot/fmx-df-silicon
gh run list -R androidpoeple-research-bot/fmx-df-silicon --limit 5
gh run download <run-id> -R androidpoeple-research-bot/fmx-df-silicon -D ./eda-artifacts
```
