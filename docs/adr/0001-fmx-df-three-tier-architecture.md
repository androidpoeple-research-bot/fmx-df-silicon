# ADR-0001: FMX-DF Single-ISA Three-Tier Microarchitecture Lineup

- **Status**: Accepted
- **Date**: 2026-12-30

## Context

Embedded and edge deployments span radically different area, frequency, and memory-hierarchy constraints—from ultra-tiny scratchpad MCUs to DRAM-backed compute nodes. Meanwhile, target silicon processes must cover both mainstream **28nm** and mature-node (**65nm / 90nm / 130nm**) foundries where single-cycle 32x32 multipliers and wide combinational issue networks create severe timing walls.

## Decision

Unify the FMX-DF family under a single parameterized Verilog-2005 RTL (`rtl/fmx_df_family.v`) exposing three concrete product tiers sharing one binary-compatible ISA and hardware arena bounds enforcement (`trap_oob`):

| Tier | Core Configuration | Target Role |
| :--- | :--- | :--- |
| **FMX-Nano (`fmx_nano`)** | 8-slot dataflow window, Early AGU, NVIC-lite, no DSP/FPU/L1 | Ultra-compact MCU & real-time control |
| **FMX-Pro (`fmx_pro`)** | Adds 8-bit partial-product 4-cyc MUL/MAC, 32-cyc DIV, 4-cyc FP32 FPU | High-efficiency DSP & signal/math edge core |
| **FMX-Ultra (`fmx_ultra`)** | 16-slot window, 64B 16-word burst L1 + prefetcher, async DMA ping-pong, 16-entry 2-bit BHT | DRAM-backed application & streaming compute |

Key microarchitectural choices:
1. **8-Bit Partial-Product Pipelining**: Splitting 32x32 integer multiply/MAC and 24x24 FP32 mantissa multiply across 4 cycles reduces flattened CMOS2 longest topological path on `fmx_pro` from `126` to `91` levels and trims cell count by ~16%, enabling clean timing closure on both 28nm and mature nodes.
2. **Deterministic Active-Window Energy Accounting**: The testbench brackets execution with `$dumpvars` and `$dumpoff` at `retired_cnt == 200` so VCD toggle counts measure pure active execution without idle contamination.

## Consequences

- Software compiled for `FMX-Nano` runs unchanged across `FMX-Pro` and `FMX-Ultra`.
- Cloud CI (`.github/workflows/eda-sim.yml`) verifies all 7 architectural simulation scenarios (Verilator FST + Icarus toggle audit) and runs 3-tier Yosys CMOS2 + Nangate45 standard-cell synthesis on every change.
- Future frequency optimization for `FMX-Ultra` (currently `ltp = 137` due to 16-slot arbitration + AGU + L1 tag check in S1) will split S1 into a dedicated tag-lookup pipeline stage in a follow-up ADR.
