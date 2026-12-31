# FMX-DF Silicon

Unified single-ISA lightweight dataflow processor family (`FMX-Nano`, `FMX-Pro`, `FMX-Ultra`) targeting **28nm** and mature-node (**65nm / 90nm / 130nm**) silicon, with automated GitHub Actions cloud EDA simulation, formal verification, and OpenROAD post-route signoff.

## Architecture Tiers & OpenROAD Nangate45 Post-Route Signoff

| Tier | Key Features | Post-Route Fmax | Total Power | DRC | Target Role |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **FMX-Nano (`fmx_nano`)** | 8-slot window, Early AGU, NVIC-lite, hardware arena OOB trap | **549.4 MHz** | **17.07 mW** | **0** | Ultra-compact MCU & real-time control |
| **FMX-Pro (`fmx_pro`)** | Adds 8-bit partial-product 4-cyc MUL/MAC, 32-cyc DIV, 4-cyc FP32 FPU | **558.2 MHz** | **23.42 mW** | **0** | High-efficiency DSP & math edge core |
| **FMX-Ultra (`fmx_ultra`)** | 16-slot window, 64B burst L1 + prefetcher, async DMA ping-pong, 16-entry BHT | **606.8 MHz** | **78.15 mW** | **0** | DRAM-backed streaming & compute node |

See `docs/adr/0001-fmx-df-three-tier-architecture.md` for design rationale and [`docs/ISA_SPEC_v2026.12.31-isa1.1.md`](docs/ISA_SPEC_v2026.12.31-isa1.1.md) for the complete 36-instruction ISA reference manual.

## Versioning Policy (Timestamp-First, GOV-08)

FMX-DF uses a two-layer versioning contract aligned with **GOV-08**:

- **Layer 1 — Timestamp-First Release Tag:** `vYYYY.MM.DD-<suffix>` (current: **`v2026.12.31-isa1.1`**). Used for documentation filenames, release tags, and tool banners.
- **Layer 2 — Binary SemVer Contract:** **`ISA 1.1.0`** (`major.minor.patch`). Tracks instruction-encoding compatibility across RTL, assembler, and testbenches (backward-compatible additions increment `minor`; breaking encoding changes increment `major`).

Check assembler version and run the built-in 36-instruction self-test:

```bash
python3 tools/fmx_asm.py --version
# fmx_asm v2026.12.31-isa1.1 (ISA 1.1.0)

python3 tools/fmx_asm.py --self-test
```

## Verification & CI Gates

- **Formal Verification:** SymbiYosys + Z3 Bounded Model Checking (BMC) and equivalence checks integrated in CI.
- **Lint & Formatting:** Verible static linting and formatting checks.
- **Coverage:** Verilator simulation and line/toggle coverage reporting gates.
- **Physical Implementation:** OpenROAD Nangate45 post-route signoff (`0 DRC` across all 3 tiers).

## Cloud EDA Commands

```bash
# Trigger full 10-way cloud EDA matrix (Verilator FST + Yosys CMOS2/Nangate45)
gh workflow run eda-sim.yml -R androidpoeple-research-bot/fmx-df-silicon

# Download FST waveforms and synthesis reports
gh run list -R androidpoeple-research-bot/fmx-df-silicon --limit 5
gh run download <run-id> -R androidpoeple-research-bot/fmx-df-silicon -D ./eda-artifacts
```
