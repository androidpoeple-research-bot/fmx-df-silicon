#!/usr/bin/env python3
"""Zero-dependency FMX Heterogeneous SoC 28nm/45nm Die Floorplan Generator.

Grounded in verified 45nm OpenROAD Nangate45 signoff baselines:
  - fmx_nano : 0.0952 mm^2, 17.07 mW
  - fmx_pro  : 0.1460 mm^2, 23.42 mW
  - fmx_ultra: 0.2330 mm^2, 78.15 mW

Applies 28nm scaling (~0.42x area, ~0.55x dynamic power) to compute non-overlapping
macro coordinates, emits docs/fmx_soc_floorplan_28nm.svg, and prints a JSON summary
to stdout. Fails with exit code 1 if any two macros overlap or exceed die bounds.
"""

from __future__ import annotations

import json
import math
import os
import sys
from typing import Any, Dict, List, Tuple

# Verified 45nm OpenROAD Nangate45 signoff baselines
SIGNOFF_45NM = {
    "fmx_nano": {"area_mm2": 0.0952, "power_mw": 17.07},
    "fmx_pro": {"area_mm2": 0.1460, "power_mw": 23.42},
    "fmx_ultra": {"area_mm2": 0.2330, "power_mw": 78.15},
}

# 28nm scaling factors (vs. 45nm Nangate45 baseline)
SCALE_AREA_28NM = 0.42
SCALE_POWER_28NM = 0.55

# Die outline in mm (including I/O pad ring)
DIE_W_MM = 2.60
DIE_H_MM = 2.00
IO_RING_MM = 0.14

# Color palette (clean publication-grade)
ISLAND_STYLES = {
    "PD_CPU": {"label": "PD_CPU (CPU DVFS)", "fill": "#dbeafe", "stroke": "#1d4ed8", "macro_fill": "#60a5fa"},
    "PD_GPU": {"label": "PD_GPU (GPU DVFS)", "fill": "#ede9fe", "stroke": "#6d28d9", "macro_fill": "#a78bfa"},
    "PD_BB": {"label": "PD_BB (Baseband)", "fill": "#fef3c7", "stroke": "#b45309", "macro_fill": "#fbbf24"},
    "PD_AON": {"label": "PD_AON (Always-On)", "fill": "#dcfce7", "stroke": "#15803d", "macro_fill": "#4ade80"},
    "SYS": {"label": "System / Shared NoC & L2", "fill": "#f1f5f9", "stroke": "#334155", "macro_fill": "#94a3b8"},
    "PHY": {"label": "LPDDR4 PHY / Controller", "fill": "#ffe4e6", "stroke": "#be123c", "macro_fill": "#fb7185"},
}


def scaled_28nm(area_45: float, power_45: float) -> Tuple[float, float]:
    return (round(area_45 * SCALE_AREA_28NM, 4), round(power_45 * SCALE_POWER_28NM, 2))


def build_macros() -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]]]:
    """Return (power_islands, macros) in mm coordinates with routing channels."""
    u_a28, u_p28 = scaled_28nm(SIGNOFF_45NM["fmx_ultra"]["area_mm2"], SIGNOFF_45NM["fmx_ultra"]["power_mw"])
    p_a28, p_p28 = scaled_28nm(SIGNOFF_45NM["fmx_pro"]["area_mm2"], SIGNOFF_45NM["fmx_pro"]["power_mw"])
    n_a28, n_p28 = scaled_28nm(SIGNOFF_45NM["fmx_nano"]["area_mm2"], SIGNOFF_45NM["fmx_nano"]["power_mw"])

    # Power island bounding boxes inside core area [0.18..2.42] x [0.18..1.82]
    islands = [
        {"id": "PD_CPU", "x": 0.20, "y": 0.20, "w": 1.00, "h": 0.56},
        {"id": "PD_GPU", "x": 1.28, "y": 0.20, "w": 1.12, "h": 0.56},
        {"id": "SYS",    "x": 0.20, "y": 0.82, "w": 1.48, "h": 0.44},
        {"id": "PD_BB",  "x": 1.76, "y": 0.82, "w": 0.64, "h": 0.44},
        {"id": "PD_AON", "x": 0.20, "y": 1.32, "w": 1.12, "h": 0.48},
        {"id": "PHY",    "x": 1.40, "y": 1.32, "w": 1.00, "h": 0.48},
    ]

    # Individual hard/soft macros placed inside their respective islands
    # Floorplan rectangle area >= scaled silicon area to account for routing/utilization (~70-85%)
    macros = [
        # PD_CPU
        {
            "name": "FMX-Ultra",
            "sub": "Host CPU (16-slot)",
            "island": "PD_CPU",
            "x": 0.24, "y": 0.28, "w": 0.42, "h": 0.34,
            "area_45nm_mm2": SIGNOFF_45NM["fmx_ultra"]["area_mm2"],
            "power_45nm_mw": SIGNOFF_45NM["fmx_ultra"]["power_mw"],
            "area_28nm_mm2": u_a28,
            "power_28nm_mw": u_p28,
            "source": "OpenROAD Nangate45 signoff",
        },
        {
            "name": "FMX-Pro",
            "sub": "Realtime / DSP",
            "island": "PD_CPU",
            "x": 0.70, "y": 0.28, "w": 0.30, "h": 0.34,
            "area_45nm_mm2": SIGNOFF_45NM["fmx_pro"]["area_mm2"],
            "power_45nm_mw": SIGNOFF_45NM["fmx_pro"]["power_mw"],
            "area_28nm_mm2": p_a28,
            "power_28nm_mw": p_p28,
            "source": "OpenROAD Nangate45 signoff",
        },
        {
            "name": "CPU L1$",
            "sub": "32KB I/D+BHT",
            "island": "PD_CPU",
            "x": 1.03, "y": 0.28, "w": 0.14, "h": 0.34,
            "area_45nm_mm2": 0.1100,
            "power_45nm_mw": 18.00,
            "area_28nm_mm2": 0.0462,
            "power_28nm_mw": 9.90,
            "source": "28nm 6T SRAM estimate",
        },
        # PD_GPU
        {
            "name": "FMX-G Pro",
            "sub": "2-CU Shader Cluster",
            "island": "PD_GPU",
            "x": 1.32, "y": 0.28, "w": 0.68, "h": 0.34,
            "area_45nm_mm2": 0.5400,
            "power_45nm_mw": 165.00,
            "area_28nm_mm2": 0.2268,
            "power_28nm_mw": 90.75,
            "source": "Scaled 2-CU projection",
        },
        {
            "name": "GPU SRAM",
            "sub": "64KB Tile/Tex",
            "island": "PD_GPU",
            "x": 2.04, "y": 0.28, "w": 0.32, "h": 0.34,
            "area_45nm_mm2": 0.2400,
            "power_45nm_mw": 34.00,
            "area_28nm_mm2": 0.1008,
            "power_28nm_mw": 18.70,
            "source": "28nm 6T SRAM estimate",
        },
        # System / Shared
        {
            "name": "Shared L2 + SRAM",
            "sub": "256KB + 16KB SPAD",
            "island": "SYS",
            "x": 0.24, "y": 0.90, "w": 0.88, "h": 0.30,
            "area_45nm_mm2": 0.6200,
            "power_45nm_mw": 68.00,
            "area_28nm_mm2": 0.2604,
            "power_28nm_mw": 37.40,
            "source": "28nm 6T SRAM estimate",
        },
        {
            "name": "4x4 NoC Xbar",
            "sub": "RR Arb + Firewall",
            "island": "SYS",
            "x": 1.16, "y": 0.90, "w": 0.48, "h": 0.30,
            "area_45nm_mm2": 0.1800,
            "power_45nm_mw": 32.00,
            "area_28nm_mm2": 0.0756,
            "power_28nm_mw": 17.60,
            "source": "RTL projection",
        },
        # PD_BB
        {
            "name": "FMX-BB Modem",
            "sub": "OFDM + FEC DSP",
            "island": "PD_BB",
            "x": 1.80, "y": 0.90, "w": 0.56, "h": 0.30,
            "area_45nm_mm2": 0.3900,
            "power_45nm_mw": 92.00,
            "area_28nm_mm2": 0.1638,
            "power_28nm_mw": 50.60,
            "source": "Modem projection",
        },
        # PD_AON
        {
            "name": "FMX-Nano",
            "sub": "Security / PMU",
            "island": "PD_AON",
            "x": 0.24, "y": 1.40, "w": 0.26, "h": 0.34,
            "area_45nm_mm2": SIGNOFF_45NM["fmx_nano"]["area_mm2"],
            "power_45nm_mw": SIGNOFF_45NM["fmx_nano"]["power_mw"],
            "area_28nm_mm2": n_a28,
            "power_28nm_mw": n_p28,
            "source": "OpenROAD Nangate45 signoff",
        },
        {
            "name": "AON PMU/PLL",
            "sub": "DVFS + 32kHz/GHz",
            "island": "PD_AON",
            "x": 0.54, "y": 1.40, "w": 0.36, "h": 0.34,
            "area_45nm_mm2": 0.2200,
            "power_45nm_mw": 14.00,
            "area_28nm_mm2": 0.0924,
            "power_28nm_mw": 7.70,
            "source": "Analog/PMU estimate",
        },
        {
            "name": "Sys Periph",
            "sub": "UART/Tmr/JTAG/ROM",
            "island": "PD_AON",
            "x": 0.94, "y": 1.40, "w": 0.34, "h": 0.34,
            "area_45nm_mm2": 0.1300,
            "power_45nm_mw": 9.50,
            "area_28nm_mm2": 0.0546,
            "power_28nm_mw": 5.23,
            "source": "RTL projection",
        },
        # PHY
        {
            "name": "LPDDR4 PHY",
            "sub": "32-bit + Ctrl",
            "island": "PHY",
            "x": 1.44, "y": 1.40, "w": 0.92, "h": 0.34,
            "area_45nm_mm2": 0.6800,
            "power_45nm_mw": 145.00,
            "area_28nm_mm2": 0.2856,
            "power_28nm_mw": 79.75,
            "source": "28nm PHY estimate",
        },
    ]

    return islands, macros


def check_no_overlaps(macros: List[Dict[str, Any]]) -> None:
    """Assert every macro stays inside the core die boundary and has zero overlaps."""
    inner_min_x = IO_RING_MM
    inner_min_y = IO_RING_MM
    inner_max_x = DIE_W_MM - IO_RING_MM
    inner_max_y = DIE_H_MM - IO_RING_MM
    eps = 1e-9

    for m in macros:
        x0, y0 = m["x"], m["y"]
        x1, y1 = x0 + m["w"], y0 + m["h"]
        if x0 < inner_min_x - eps or y0 < inner_min_y - eps or x1 > inner_max_x + eps or y1 > inner_max_y + eps:
            raise ValueError(f"Macro {m['name']} exceeds core die boundary: ({x0},{y0})-({x1},{y1})")

    for i in range(len(macros)):
        a = macros[i]
        ax0, ay0, ax1, ay1 = a["x"], a["y"], a["x"] + a["w"], a["y"] + a["h"]
        for j in range(i + 1, len(macros)):
            b = macros[j]
            bx0, by0, bx1, by1 = b["x"], b["y"], b["x"] + b["w"], b["y"] + b["h"]
            overlap_x = min(ax1, bx1) - max(ax0, bx0)
            overlap_y = min(ay1, by1) - max(ay0, by0)
            if overlap_x > eps and overlap_y > eps:
                raise ValueError(
                    f"Overlap detected between {a['name']} and {b['name']}: "
                    f"{overlap_x:.4f}mm x {overlap_y:.4f}mm"
                )


def escape_xml(text: str) -> str:
    return (
        text.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
    )


def render_svg(islands: List[Dict[str, Any]], macros: List[Dict[str, Any]], out_path: str) -> Dict[str, Any]:
    scale = 320.0  # px per mm
    margin_l = 70.0
    margin_t = 90.0
    die_px_w = DIE_W_MM * scale
    die_px_h = DIE_H_MM * scale
    legend_w = 340.0
    svg_w = margin_l + die_px_w + legend_w + 40.0
    svg_h = margin_t + die_px_h + 70.0

    def tx(x_mm: float) -> float:
        return margin_l + x_mm * scale

    def ty(y_mm: float) -> float:
        return margin_t + y_mm * scale

    total_area_45 = round(sum(m["area_45nm_mm2"] for m in macros), 4)
    total_area_28 = round(sum(m["area_28nm_mm2"] for m in macros), 4)
    total_power_45 = round(sum(m["power_45nm_mw"] for m in macros), 2)
    total_power_28 = round(sum(m["power_28nm_mw"] for m in macros), 2)
    die_area_mm2 = round(DIE_W_MM * DIE_H_MM, 2)
    util_pct = round(100.0 * total_area_28 / ((DIE_W_MM - 2 * IO_RING_MM) * (DIE_H_MM - 2 * IO_RING_MM)), 1)

    lines: List[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{svg_w:.0f}" height="{svg_h:.0f}" viewBox="0 0 {svg_w:.0f} {svg_h:.0f}">',
        "<style>",
        "  text { font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif; }",
        "  .title { font-size: 20px; font-weight: 700; fill: #0f172a; }",
        "  .subtitle { font-size: 12px; fill: #475569; }",
        "  .island-lbl { font-size: 11px; font-weight: 700; }",
        "  .macro-title { font-size: 12px; font-weight: 700; fill: #0f172a; }",
        "  .macro-sub { font-size: 10px; fill: #1e293b; }",
        "  .macro-metric { font-size: 9.5px; fill: #0f172a; }",
        "  .axis { font-size: 10px; fill: #475569; }",
        "  .legend-hdr { font-size: 13px; font-weight: 700; fill: #0f172a; }",
        "  .legend-txt { font-size: 11px; fill: #1e293b; }",
        "</style>",
        f'<rect x="0" y="0" width="{svg_w:.0f}" height="{svg_h:.0f}" fill="#ffffff"/>',
        f'<text x="{margin_l:.0f}" y="38" class="title">FMX Heterogeneous SoC — 28nm Die Floorplan</text>',
        (
            f'<text x="{margin_l:.0f}" y="58" class="subtitle">'
            f'Die: {DIE_W_MM:.2f} mm x {DIE_H_MM:.2f} mm ({die_area_mm2:.2f} mm&#178;) | '
            f'Macros: {total_area_28:.3f} mm&#178; / {total_power_28:.1f} mW | '
            f'45nm-&gt;28nm scale: 0.42x area, 0.55x dyn. power'
            f'</text>'
        ),
        # Outer I/O Ring
        f'<rect x="{tx(0):.1f}" y="{ty(0):.1f}" width="{die_px_w:.1f}" height="{die_px_h:.1f}" fill="#e2e8f0" stroke="#0f172a" stroke-width="2.5" rx="4"/>',
        f'<text x="{tx(DIE_W_MM / 2):.1f}" y="{ty(0.085):.1f}" text-anchor="middle" class="axis">I/O Pad Ring (0.14 mm perimeter)</text>',
        # Core region inside I/O ring
        (
            f'<rect x="{tx(IO_RING_MM):.1f}" y="{ty(IO_RING_MM):.1f}" '
            f'width="{(DIE_W_MM - 2 * IO_RING_MM) * scale:.1f}" '
            f'height="{(DIE_H_MM - 2 * IO_RING_MM) * scale:.1f}" '
            f'fill="#f8fafc" stroke="#64748b" stroke-width="1.2"/>'
        ),
    ]

    # Power Islands
    for isl in islands:
        st = ISLAND_STYLES[isl["id"]]
        lines.append(
            f'<rect x="{tx(isl["x"]):.1f}" y="{ty(isl["y"]):.1f}" '
            f'width="{isl["w"] * scale:.1f}" height="{isl["h"] * scale:.1f}" '
            f'fill="{st["fill"]}" stroke="{st["stroke"]}" stroke-width="1.8" stroke-dasharray="6,3" rx="6"/>'
        )
        lines.append(
            f'<text x="{tx(isl["x"]) + 10:.1f}" y="{ty(isl["y"]) + 18:.1f}" '
            f'class="island-lbl" fill="{st["stroke"]}">{escape_xml(st["label"])}</text>'
        )

    # Macros
    for m in macros:
        st = ISLAND_STYLES[m["island"]]
        mx = tx(m["x"])
        my = ty(m["y"])
        mw = m["w"] * scale
        mh = m["h"] * scale
        cx = mx + mw / 2.0
        cy = my + mh / 2.0
        lines.append(
            f'<rect x="{mx:.1f}" y="{my:.1f}" width="{mw:.1f}" height="{mh:.1f}" '
            f'fill="{st["macro_fill"]}" fill-opacity="0.72" stroke="#0f172a" stroke-width="1.2" rx="4"/>'
        )
        if mw >= 90:
            lines.append(f'<text x="{cx:.1f}" y="{cy - 12:.1f}" text-anchor="middle" class="macro-title">{escape_xml(m["name"])}</text>')
            lines.append(f'<text x="{cx:.1f}" y="{cy + 4:.1f}" text-anchor="middle" class="macro-sub">{escape_xml(m["sub"])}</text>')
            lines.append(
                f'<text x="{cx:.1f}" y="{cy + 20:.1f}" text-anchor="middle" class="macro-metric">'
                f'{m["area_28nm_mm2"]:.3f} mm&#178; | {m["power_28nm_mw"]:.1f} mW</text>'
            )
        else:
            lines.append(f'<text x="{cx:.1f}" y="{cy - 4:.1f}" text-anchor="middle" class="macro-metric" font-weight="700">{escape_xml(m["name"])}</text>')
            lines.append(f'<text x="{cx:.1f}" y="{cy + 10:.1f}" text-anchor="middle" class="macro-metric">{m["area_28nm_mm2"]:.3f}mm&#178;</text>')

    # Coordinate ruler ticks (mm)
    x_tick = 0.0
    while x_tick <= DIE_W_MM + 1e-6:
        px = tx(x_tick)
        lines.append(f'<line x1="{px:.1f}" y1="{ty(DIE_H_MM):.1f}" x2="{px:.1f}" y2="{ty(DIE_H_MM) + 7:.1f}" stroke="#475569" stroke-width="1"/>')
        lines.append(f'<text x="{px:.1f}" y="{ty(DIE_H_MM) + 21:.1f}" text-anchor="middle" class="axis">{x_tick:.1f}</text>')
        x_tick = round(x_tick + 0.5, 2)
    lines.append(f'<text x="{tx(DIE_W_MM / 2):.1f}" y="{ty(DIE_H_MM) + 40:.1f}" text-anchor="middle" class="axis">Die Width X (mm)</text>')

    y_tick = 0.0
    while y_tick <= DIE_H_MM + 1e-6:
        py = ty(y_tick)
        lines.append(f'<line x1="{tx(0) - 7:.1f}" y1="{py:.1f}" x2="{tx(0):.1f}" y2="{py:.1f}" stroke="#475569" stroke-width="1"/>')
        lines.append(f'<text x="{tx(0) - 12:.1f}" y="{py + 4:.1f}" text-anchor="end" class="axis">{y_tick:.1f}</text>')
        y_tick = round(y_tick + 0.5, 2)
    lines.append(
        f'<text x="22" y="{ty(DIE_H_MM / 2):.1f}" text-anchor="middle" class="axis" '
        f'transform="rotate(-90 22 {ty(DIE_H_MM / 2):.1f})">Die Height Y (mm)</text>'
    )

    # Right-side Legend & Power/Area Summary
    lx = margin_l + die_px_w + 26.0
    ly = margin_t
    lines.append(f'<rect x="{lx:.1f}" y="{ly:.1f}" width="{legend_w - 10:.1f}" height="{die_px_h:.1f}" fill="#f8fafc" stroke="#cbd5e1" stroke-width="1.2" rx="6"/>')
    lines.append(f'<text x="{lx + 16:.1f}" y="{ly + 28:.1f}" class="legend-hdr">Power Islands Legend</text>')

    cy = ly + 52.0
    for isl_id in ("PD_CPU", "PD_GPU", "PD_BB", "PD_AON", "SYS", "PHY"):
        st = ISLAND_STYLES[isl_id]
        lines.append(
            f'<rect x="{lx + 16:.1f}" y="{cy - 11:.1f}" width="16" height="14" '
            f'fill="{st["macro_fill"]}" stroke="{st["stroke"]}" stroke-width="1.2" rx="2"/>'
        )
        lines.append(f'<text x="{lx + 40:.1f}" y="{cy:.1f}" class="legend-txt">{escape_xml(st["label"])}</text>')
        cy += 24.0

    cy += 14.0
    lines.append(f'<line x1="{lx + 14:.1f}" y1="{cy:.1f}" x2="{lx + legend_w - 24:.1f}" y2="{cy:.1f}" stroke="#cbd5e1" stroke-width="1"/>')
    cy += 26.0
    lines.append(f'<text x="{lx + 16:.1f}" y="{cy:.1f}" class="legend-hdr">Area &amp; Power Summary</text>')
    cy += 26.0
    summary_rows = [
        ("Die Outline", f"{DIE_W_MM:.2f} x {DIE_H_MM:.2f} mm ({die_area_mm2:.2f} mm&#178;)"),
        ("Core Region", f"{DIE_W_MM - 2 * IO_RING_MM:.2f} x {DIE_H_MM - 2 * IO_RING_MM:.2f} mm"),
        ("Macro Util. (28nm)", f"{util_pct:.1f}% (excl. I/O ring)"),
        ("Total Macros (45nm)", f"{total_area_45:.3f} mm&#178; / {total_power_45:.1f} mW"),
        ("Total Macros (28nm)", f"{total_area_28:.3f} mm&#178; / {total_power_28:.1f} mW"),
    ]
    for k, v in summary_rows:
        lines.append(f'<text x="{lx + 16:.1f}" y="{cy:.1f}" class="legend-txt" font-weight="600">{k}:</text>')
        lines.append(f'<text x="{lx + 16:.1f}" y="{cy + 16:.1f}" class="legend-txt">{v}</text>')
        cy += 40.0

    cy += 8.0
    lines.append(f'<line x1="{lx + 14:.1f}" y1="{cy:.1f}" x2="{lx + legend_w - 24:.1f}" y2="{cy:.1f}" stroke="#cbd5e1" stroke-width="1"/>')
    cy += 24.0
    lines.append(f'<text x="{lx + 16:.1f}" y="{cy:.1f}" class="legend-hdr">45nm OpenROAD Baselines</text>')
    cy += 22.0
    for key in ("fmx_ultra", "fmx_pro", "fmx_nano"):
        b = SIGNOFF_45NM[key]
        a28, p28 = scaled_28nm(b["area_mm2"], b["power_mw"])
        lines.append(
            f'<text x="{lx + 16:.1f}" y="{cy:.1f}" class="axis">'
            f'{key}: {b["area_mm2"]:.4f}&#8594;{a28:.4f} mm&#178; | {b["power_mw"]:.1f}&#8594;{p28:.1f} mW'
            f'</text>'
        )
        cy += 20.0

    lines.append(f'<text x="{lx + 16:.1f}" y="{ly + die_px_h - 14:.1f}" class="axis">Generated by scripts/gen_soc_floorplan.py</text>')
    lines.append("</svg>")

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")

    return {
        "die_mm": {"width": DIE_W_MM, "height": DIE_H_MM, "area_mm2": die_area_mm2, "io_ring_mm": IO_RING_MM},
        "scaling_28nm_vs_45nm": {"area_factor": SCALE_AREA_28NM, "power_factor": SCALE_POWER_28NM},
        "totals": {
            "area_45nm_mm2": total_area_45,
            "area_28nm_mm2": total_area_28,
            "power_45nm_mw": total_power_45,
            "power_28nm_mw": total_power_28,
            "core_macro_utilization_pct": util_pct,
        },
        "verified_45nm_baselines": SIGNOFF_45NM,
        "macro_count": len(macros),
        "overlap_check": "PASS (0 overlaps)",
        "svg_path": out_path,
        "macros": macros,
    }


def main() -> int:
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out_svg = os.path.join(repo_root, "docs", "fmx_soc_floorplan_28nm.svg")
    islands, macros = build_macros()
    check_no_overlaps(macros)
    summary = render_svg(islands, macros, out_svg)
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
