# FMX-DF Silicon

Unified single-ISA lightweight dataflow processor family (`FMX-Nano`, `FMX-Pro`, `FMX-Ultra`) targeting **28nm** and mature-node (**65nm / 90nm / 130nm**) silicon, with automated GitHub Actions cloud EDA simulation and synthesis.

## Architecture Tiers

| Tier | Key Features | Target Role |
| :--- | :--- | :--- |
| **FMX-Nano (`fmx_nano`)** | 8-slot window, Early AGU, NVIC-lite, hardware arena OOB trap | Ultra-compact MCU & real-time control |
| **FMX-Pro (`fmx_pro`)** | Adds 8-bit partial-product 4-cyc MUL/MAC, 32-cyc DIV, 4-cyc FP32 FPU | High-efficiency DSP & math edge core |
| **FMX-Ultra (`fmx_ultra`)** | 16-slot window, 64B burst L1 + prefetcher, async DMA ping-pong, 16-entry BHT | DRAM-backed streaming & compute node |

See `docs/adr/0001-fmx-df-three-tier-architecture.md` for design rationale.

## Cloud EDA Commands

```bash
# Trigger full 10-way cloud EDA matrix (Verilator FST + Yosys CMOS2/Nangate45)
gh workflow run eda-sim.yml -R androidpoeple-research-bot/fmx-df-silicon

# Download FST waveforms and synthesis reports
gh run list -R androidpoeple-research-bot/fmx-df-silicon --limit 5
gh run download <run-id> -R androidpoeple-research-bot/fmx-df-silicon -D ./eda-artifacts
```
