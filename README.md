# FMX-DF Silicon

Unified single-ISA lightweight dataflow processor family (`FMX-Nano`, `FMX-Pro`, `FMX-Ultra`) with automated cloud EDA simulation and synthesis via GitHub Actions.

## Architecture Tiers

- **FMX-Nano (`fmx_nano`)**: 8-slot dataflow window, Early AGU, NVIC-lite, hardware arena OOB trap (`trap_oob`).
- **FMX-Pro (`fmx_pro`)**: Adds 8-bit partial-product pipelined 32x32 MUL/MAC, 32-cycle DIV, and pipelined FP32 FPU.
- **FMX-Ultra (`fmx_ultra`)**: 16-slot dataflow window, 64B 16-word burst L1 + next-line prefetcher, async DMA ping-pong engine, and 16-entry 2-bit BHT.

## Remote Cloud Simulation (GitHub Actions)

Trigger a full matrix run (Verilator `.fst` waveforms + Icarus active-window toggle counting + Yosys/ABC CMOS2 & Nangate45 standard-cell synthesis):

```bash
gh workflow run eda-sim.yml -R androidpoeple-research-bot/fmx-df-silicon
```

Download the resulting `.fst` waveforms and synthesis reports:

```bash
gh run list -R androidpoeple-research-bot/fmx-df-silicon --limit 5
gh run download <run-id> -R androidpoeple-research-bot/fmx-df-silicon -D ./eda-artifacts
```
