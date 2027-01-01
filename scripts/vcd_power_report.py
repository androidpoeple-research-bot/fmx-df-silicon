#!/usr/bin/env python3
"""Workload-driven VCD toggle & Nangate45 dynamic power estimator.

Parses an active-workload VCD waveform and a Yosys Nangate45 synthesis log,
computing true switching activity (alpha = toggles / (signals * cycles)) and
scaling typical-corner 45nm dynamic power accordingly.
"""

from __future__ import annotations

import argparse
import pathlib
import re
import sys
from typing import Dict, Set


def parse_vcd_activity(vcd_path: pathlib.Path, clk_period_ns: float = 10.0) -> Dict[str, float]:
    sig_bits: Dict[str, int] = {}
    prev_val: Dict[str, str] = {}
    toggles = 0
    max_time = 0
    seen_ids: Set[str] = set()

    with vcd_path.open("r", encoding="utf-8", errors="ignore") as f:
        in_defs = True
        for raw in f:
            line = raw.strip()
            if not line:
                continue
            if in_defs:
                if line.startswith("$var"):
                    parts = line.split()
                    if len(parts) >= 5:
                        width = int(parts[2])
                        code = parts[3]
                        if code not in seen_ids:
                            seen_ids.add(code)
                            sig_bits[code] = width
                elif line.startswith("$enddefinitions"):
                    in_defs = False
                continue

            if line.startswith("#"):
                try:
                    t = int(line[1:])
                    if t > max_time:
                        max_time = t
                except ValueError:
                    pass
                continue

            if line[0] in ("0", "1", "x", "z", "X", "Z"):
                val = line[0]
                code = line[1:]
                if code in prev_val and prev_val[code] != val:
                    toggles += 1
                prev_val[code] = val
            elif line[0] in ("b", "B"):
                parts = line.split()
                if len(parts) == 2:
                    val, code = parts[0][1:], parts[1]
                    old = prev_val.get(code)
                    if old is not None:
                        w = max(len(val), len(old))
                        v_pad = val.zfill(w)
                        o_pad = old.zfill(w)
                        toggles += sum(1 for a, b in zip(v_pad, o_pad) if a != b)
                    prev_val[code] = val

    total_bits = sum(sig_bits.values())
    # Timescale is 1ns/1ps -> max_time is in ps
    cycles = max(1.0, (max_time / 1000.0) / clk_period_ns)
    alpha = toggles / (max(1, total_bits) * cycles)
    return {
        "signals": float(len(sig_bits)),
        "total_bits": float(total_bits),
        "cycles": cycles,
        "toggles": float(toggles),
        "alpha": alpha,
    }


def parse_yosys_area_cells(yosys_log: pathlib.Path) -> Dict[str, float]:
    text = yosys_log.read_text(encoding="utf-8", errors="ignore")
    m_cells = re.findall(r"Number of cells:\s+(\d+)", text)
    m_area = re.findall(r"Chip area for module [^:]+:\s+([0-9.]+)", text)
    cells = float(m_cells[-1]) if m_cells else 0.0
    area_um2 = float(m_area[-1]) if m_area else 0.0
    return {"cells": cells, "area_um2": area_um2, "kge": area_um2 / 0.798 / 1000.0}


def main() -> int:
    ap = argparse.ArgumentParser(description="VCD workload activity & dynamic power report")
    ap.add_argument("--vcd", type=pathlib.Path, required=True)
    ap.add_argument("--yosys-log", type=pathlib.Path, required=True)
    ap.add_argument("--freq-mhz", type=float, default=500.0)
    ap.add_argument("--baseline-alpha", type=float, default=0.10)
    ap.add_argument("--baseline-dyn-mw", type=float, default=12.25)
    ap.add_argument("--leak-mw", type=float, default=0.49)
    args = ap.parse_args()

    act = parse_vcd_activity(args.vcd)
    syn = parse_yosys_area_cells(args.yosys_log)

    # Scale Nangate45 post-route dynamic power by measured workload toggle ratio
    scale = act["alpha"] / max(1e-6, args.baseline_alpha)
    est_dyn_mw = args.baseline_dyn_mw * scale
    est_tot_mw = est_dyn_mw + args.leak_mw

    print("=== Workload-Driven VCD Activity & Dynamic Power Audit ===")
    print(f"Mapped Cells (Nangate45): {int(syn['cells'])} ({syn['kge']:.2f} kGE, {syn['area_um2']:.1f} um^2)")
    print(f"Tracked Signal Bits     : {int(act['total_bits'])} across {int(act['signals'])} nets")
    print(f"Active Cycles           : {int(act['cycles'])}")
    print(f"Total Bit Toggles       : {int(act['toggles'])}")
    print(f"Measured Activity alpha : {act['alpha']:.5f} toggles/bit/cycle (baseline={args.baseline_alpha:.2f})")
    print(f"Scaled Dynamic Power    : {est_dyn_mw:.3f} mW @ {args.freq_mhz:.1f} MHz")
    print(f"Estimated Total Power   : {est_tot_mw:.3f} mW (leakage={args.leak_mw:.3f} mW)")
    if act["toggles"] <= 0:
        print("FAIL: zero toggles observed in VCD", file=sys.stderr)
        return 1
    print("PASS: vcd_power_report")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
