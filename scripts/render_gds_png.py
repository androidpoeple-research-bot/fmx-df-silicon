#!/usr/bin/env python3
"""KLayout batch script to render ORFS 6_final.gds to a PNG layout snapshot.

Usage inside the OpenROAD-flow-scripts container:
    klayout -zz -r scripts/render_gds_png.py \\
        -rd gds=flow/results/nangate45/fmx_ultra/base/6_final.gds \\
        -rd out=flow/reports/nangate45/fmx_ultra/base/6_final.png \\
        -rd lyp=flow/platforms/nangate45/NangateOpenCellLibrary.lyp \\
        -rd width=1600 -rd height=1600
"""

from __future__ import annotations

import os
import sys


def _param(name: str, default: str) -> str:
    """Read parameter from KLayout -rd globals or environment variables."""
    if name in globals():
        return str(globals()[name])
    return os.environ.get(f"KLAYOUT_{name.upper()}", default)


def render_gds_to_png() -> int:
    try:
        import pya  # type: ignore[import-not-found]
    except ImportError:
        print(
            "Error: 'pya' module not found. Run this script with KLayout:\n"
            "  klayout -zz -r scripts/render_gds_png.py -rd gds=<6_final.gds> -rd out=<6_final.png>",
            file=sys.stderr,
        )
        return 1

    gds_path = _param("gds", "6_final.gds")
    out_path = _param("out", "6_final.png")
    lyp_path = _param("lyp", "")
    width = int(_param("width", "1600"))
    height = int(_param("height", "1600"))

    if not os.path.isfile(gds_path):
        print(f"Error: GDS file not found: {gds_path}", file=sys.stderr)
        return 2

    app = pya.Application.instance()
    mw = app.main_window()
    mw.load_layout(gds_path, 0)
    view = mw.current_view()

    if lyp_path and os.path.isfile(lyp_path):
        view.load_layer_props(lyp_path)
    else:
        view.add_missing_layers()

    view.max_hier()
    view.zoom_fit()
    view.set_config("background-color", "#0d1117")
    view.set_config("grid-visible", "false")
    view.save_image(out_path, width, height)
    print(f"Rendered {gds_path} -> {out_path} ({width}x{height})")
    return 0


if __name__ == "__main__":
    raise SystemExit(render_gds_to_png())
