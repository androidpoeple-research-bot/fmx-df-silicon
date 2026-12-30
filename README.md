# FMX-DF Silicon

Unified single-ISA lightweight dataflow processor family (`FMX-Nano`, `FMX-Pro`, `FMX-Ultra`) targeting **28nm** and mature-node (**65nm / 90nm / 130nm**) silicon, backed by automated GitHub Actions cloud EDA simulation and synthesis.

## Architecture Tiers

| Tier | Key Features | Target Role |
| :--- | :--- | :--- |
| **FMX-Nano (`fmx_nano`)** | 8-slot window, Early AGU, NVIC-lite, hardware arena OOB trap | Ultra-compact MCU & real-time control |
| **FMX-Pro (`fmx_pro`)** | Adds 8-bit partial-product 4-cyc MUL/MAC, 32-cyc DIV, 4-cyc FP32 FPU | High-efficiency DSP & math edge core |
| **FMX-Ultra (`fmx_ultra`)** | 16-slot window, 64B burst L1 + prefetcher, async DMA ping-pong, 16-entry BHT | DRAM-backed streaming & compute node |

See `docs/adr/0001-fmx-df-three-tier-architecture.md` for design rationale and `AGENTS.md` for repository engineering contracts.

## Engineering Gates

- **`scripts/verify_gates.py`**: Zero-dependency fail-closed gate verifying LF line endings, Python syntax, 40-char Action SHA pinning, minimal `contents: read` permissions, simulation IPC/OOB contracts, and CMOS2 cell/depth monotonic ratchets.
- **`.github/workflows/repo-gates.yml`**: Fast (<20s) governance + Verilator `--lint-only` across all three tiers on every PR.
- **`.github/workflows/eda-sim.yml`**: 10-way parallel Verilator FST + Icarus toggle + Yosys CMOS2/Nangate45 synthesis matrix.

## Quick Commands

```bash
# Local hygiene & supply-chain gate
python3 scripts/verify_gates.py --hygiene

# Trigger full cloud EDA matrix
gh workflow run eda-sim.yml -R androidpoeple-research-bot/fmx-df-silicon

# Download FST waveforms and synthesis reports
gh run list -R androidpoeple-research-bot/fmx-df-silicon --limit 5
gh run download <run-id> -R androidpoeple-research-bot/fmx-df-silicon -D ./eda-artifacts
```
