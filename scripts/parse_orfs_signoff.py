#!/usr/bin/env python3
"""Parse ORFS logs/*.json and reports/6_finish.rpt into structured JSON and Markdown."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
import sys
from typing import Any

NUM_RE = r"[-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?"

STARTPOINT_RE = re.compile(r"^\s*Startpoint:\s*(\S+)")
ENDPOINT_RE = re.compile(r"^\s*Endpoint:\s*(\S+)")
PATH_TYPE_RE = re.compile(r"^\s*Path Type:\s*(max|min)\b", re.IGNORECASE)
SLACK_RE = re.compile(rf"^\s*({NUM_RE})\s+slack\s*\((MET|VIOLATED)(?::[^)]*)?\)", re.IGNORECASE)
ARRIVAL_RE = re.compile(rf"^\s*({NUM_RE})\s+data arrival time\b", re.IGNORECASE)
REQUIRED_RE = re.compile(rf"^\s*({NUM_RE})\s+data required time\b", re.IGNORECASE)
WNS_RE = re.compile(rf"\bwns\b[^-\d+]*({NUM_RE})", re.IGNORECASE)
TNS_RE = re.compile(rf"\btns\b[^-\d+]*({NUM_RE})", re.IGNORECASE)
POWER_TOTAL_ROW_RE = re.compile(
    rf"^\s*Total\s+({NUM_RE})\s+({NUM_RE})\s+({NUM_RE})\s+({NUM_RE})\b"
)
CREATE_CLOCK_RE = re.compile(rf"create_clock\b.*?-period\s+({NUM_RE})")


def _to_float(value: Any) -> float | None:
    if value is None or isinstance(value, bool):
        return None
    if isinstance(value, (int, float)):
        return float(value)
    if isinstance(value, str):
        try:
            return float(value.strip())
        except ValueError:
            return None
    return None


def _to_int(value: Any) -> int | None:
    if value is None or isinstance(value, bool):
        return None
    if isinstance(value, int):
        return value
    if isinstance(value, float):
        return int(round(value))
    if isinstance(value, str):
        try:
            return int(round(float(value.strip())))
        except ValueError:
            return None
    return None


def _pick(data: dict[str, Any], *keys: str) -> Any:
    for key in keys:
        if key in data and data[key] is not None:
            return data[key]
    return None


def load_orfs_logs_json(logs_dir: Path | None) -> dict[str, Any]:
    """Merge ORFS stage JSON files (sorted so later stages override earlier ones)."""
    merged: dict[str, Any] = {}
    if not logs_dir or not logs_dir.is_dir():
        return merged

    for path in sorted(logs_dir.glob("*.json")):
        try:
            payload = json.loads(path.read_text(encoding="utf-8", errors="replace"))
        except json.JSONDecodeError:
            continue
        if isinstance(payload, dict):
            merged.update(payload)
    return merged


def detect_clk_period_from_sdc(run_dir: Path | None) -> float | None:
    if not run_dir or not run_dir.is_dir():
        return None
    candidates = [
        run_dir / "constraint.sdc",
        run_dir / "results" / "6_final.sdc",
    ]
    for sdc_path in candidates:
        if sdc_path.is_file():
            text = sdc_path.read_text(encoding="utf-8", errors="replace")
            m = CREATE_CLOCK_RE.search(text)
            if m:
                return float(m.group(1))
    return None


def parse_finish_report(report_path: Path | None) -> dict[str, Any]:
    """Extract setup (max) and hold (min) critical paths, WNS/TNS, and power from 6_finish.rpt."""
    result: dict[str, Any] = {
        "setup_startpoint": None,
        "setup_endpoint": None,
        "setup_wns_ns": None,
        "setup_tns_ns": None,
        "setup_arrival_ns": None,
        "setup_required_ns": None,
        "hold_startpoint": None,
        "hold_endpoint": None,
        "hold_wns_ns": None,
        "hold_tns_ns": None,
        "hold_arrival_ns": None,
        "hold_required_ns": None,
        "internal_power_mw": None,
        "switching_power_mw": None,
        "leakage_power_mw": None,
        "total_power_mw": None,
    }
    if not report_path or not report_path.is_file():
        return result

    lines = report_path.read_text(encoding="utf-8", errors="replace").splitlines()
    cur_start: str | None = None
    cur_end: str | None = None
    cur_type: str | None = None
    cur_arrival: float | None = None
    cur_required: float | None = None
    in_tns_section: str | None = None

    def flush_path(slack_val: float) -> None:
        if cur_type == "max":
            prev = result["setup_wns_ns"]
            if prev is None or slack_val < prev:
                result["setup_wns_ns"] = slack_val
                result["setup_startpoint"] = cur_start
                result["setup_endpoint"] = cur_end
                result["setup_arrival_ns"] = cur_arrival
                result["setup_required_ns"] = cur_required
        elif cur_type == "min":
            prev = result["hold_wns_ns"]
            if prev is None or slack_val < prev:
                result["hold_wns_ns"] = slack_val
                result["hold_startpoint"] = cur_start
                result["hold_endpoint"] = cur_end
                result["hold_arrival_ns"] = cur_arrival
                result["hold_required_ns"] = cur_required

    for line in lines:
        low = line.lower()
        if "tns max" in low or "setup tns" in low:
            in_tns_section = "max"
        elif "tns min" in low or "hold tns" in low:
            in_tns_section = "min"

        m_sp = STARTPOINT_RE.match(line)
        if m_sp:
            cur_start = m_sp.group(1)
            cur_end = None
            cur_type = None
            cur_arrival = None
            cur_required = None
            continue

        m_ep = ENDPOINT_RE.match(line)
        if m_ep:
            cur_end = m_ep.group(1)
            continue

        m_pt = PATH_TYPE_RE.match(line)
        if m_pt:
            cur_type = m_pt.group(1).lower()
            continue

        m_arr = ARRIVAL_RE.match(line)
        if m_arr:
            cur_arrival = float(m_arr.group(1))
            continue

        m_req = REQUIRED_RE.match(line)
        if m_req:
            cur_required = float(m_req.group(1))
            continue

        m_slk = SLACK_RE.match(line)
        if m_slk:
            flush_path(float(m_slk.group(1)))
            cur_start = None
            cur_end = None
            cur_type = None
            cur_arrival = None
            cur_required = None
            continue

        if in_tns_section == "max" and result["setup_tns_ns"] is None:
            m_tns = TNS_RE.search(line)
            if m_tns:
                result["setup_tns_ns"] = float(m_tns.group(1))
        elif in_tns_section == "min" and result["hold_tns_ns"] is None:
            m_tns = TNS_RE.search(line)
            if m_tns:
                result["hold_tns_ns"] = float(m_tns.group(1))

        m_wns = WNS_RE.search(line)
        if m_wns and ("max" in low or "setup" in low) and result["setup_wns_ns"] is None:
            result["setup_wns_ns"] = float(m_wns.group(1))
        elif m_wns and ("min" in low or "hold" in low) and result["hold_wns_ns"] is None:
            result["hold_wns_ns"] = float(m_wns.group(1))

        m_pwr = POWER_TOTAL_ROW_RE.match(line)
        if m_pwr:
            # OpenSTA report_power outputs Watts by default.
            result["internal_power_mw"] = float(m_pwr.group(1)) * 1000.0
            result["switching_power_mw"] = float(m_pwr.group(2)) * 1000.0
            result["leakage_power_mw"] = float(m_pwr.group(3)) * 1000.0
            result["total_power_mw"] = float(m_pwr.group(4)) * 1000.0

    return result


def parse_run(
    *,
    label: str,
    run_dir: Path | None,
    logs_dir: Path | None,
    report_path: Path | None,
    clk_period_ns: float | None,
) -> dict[str, Any]:
    effective_logs = logs_dir or (run_dir / "logs" if run_dir else None)
    effective_report = report_path or (run_dir / "reports" / "6_finish.rpt" if run_dir else None)

    json_metrics = load_orfs_logs_json(effective_logs)
    rpt_metrics = parse_finish_report(effective_report)

    resolved_clk = clk_period_ns
    if resolved_clk is None:
        resolved_clk = _to_float(
            _pick(
                json_metrics,
                "constraints__clocks__period",
                "clock__period",
                "finish__timing__setup__period",
            )
        )
    if resolved_clk is None:
        resolved_clk = detect_clk_period_from_sdc(run_dir)

    setup_wns = rpt_metrics["setup_wns_ns"]
    if setup_wns is None:
        setup_wns = _to_float(
            _pick(
                json_metrics,
                "finish__timing__setup__ws",
                "detailedroute__timing__setup__ws",
                "finish__timing__wns_max",
            )
        )
    setup_tns = rpt_metrics["setup_tns_ns"]
    if setup_tns is None:
        setup_tns = _to_float(
            _pick(
                json_metrics,
                "finish__timing__setup__tns",
                "detailedroute__timing__setup__tns",
                "finish__timing__tns_max",
            )
        )

    hold_wns = rpt_metrics["hold_wns_ns"]
    if hold_wns is None:
        hold_wns = _to_float(
            _pick(
                json_metrics,
                "finish__timing__hold__ws",
                "detailedroute__timing__hold__ws",
                "finish__timing__wns_min",
            )
        )
    hold_tns = rpt_metrics["hold_tns_ns"]
    if hold_tns is None:
        hold_tns = _to_float(
            _pick(
                json_metrics,
                "finish__timing__hold__tns",
                "detailedroute__timing__hold__tns",
                "finish__timing__tns_min",
            )
        )

    target_freq_mhz = (1000.0 / resolved_clk) if (resolved_clk and resolved_clk > 0) else None
    effective_period_ns = (
        (resolved_clk - setup_wns)
        if (resolved_clk is not None and setup_wns is not None)
        else None
    )
    effective_fmax_mhz = (
        (1000.0 / effective_period_ns)
        if (effective_period_ns is not None and effective_period_ns > 0)
        else None
    )

    die_area = _to_float(
        _pick(
            json_metrics,
            "finish__design__die__area",
            "detailedroute__design__die__area",
            "floorplan__design__die__area",
        )
    )
    core_area = _to_float(
        _pick(
            json_metrics,
            "finish__design__core__area",
            "detailedroute__design__core__area",
            "floorplan__design__core__area",
        )
    )
    stdcell_area = _to_float(
        _pick(
            json_metrics,
            "finish__design__instance__area__stdcell",
            "finish__design__instance__area",
            "detailedroute__design__instance__area__stdcell",
            "detailedroute__design__instance__area",
        )
    )
    macro_area = _to_float(
        _pick(
            json_metrics,
            "finish__design__instance__area__macros",
            "detailedroute__design__instance__area__macros",
            "floorplan__design__instance__area__macros",
        )
    )
    util_ratio = _to_float(
        _pick(
            json_metrics,
            "finish__design__instance__utilization",
            "detailedroute__design__instance__utilization",
            "placeopt__design__instance__utilization",
        )
    )
    core_util_pct = None
    if util_ratio is not None:
        core_util_pct = util_ratio * 100.0 if util_ratio <= 1.0 else util_ratio

    wirelength_um = _to_float(
        _pick(
            json_metrics,
            "detailedroute__route__wirelength",
            "finish__route__wirelength",
            "globalroute__route__wirelength",
        )
    )
    drc_count = _to_int(
        _pick(
            json_metrics,
            "detailedroute__route__drc_errors",
            "finish__route__drc_errors",
            "detailedroute__route__drc_errors__iter:end",
        )
    )

    total_power_mw = rpt_metrics["total_power_mw"]
    if total_power_mw is None:
        pwr_w = _to_float(_pick(json_metrics, "finish__power__total"))
        total_power_mw = (pwr_w * 1000.0) if pwr_w is not None else None
    internal_power_mw = rpt_metrics["internal_power_mw"]
    if internal_power_mw is None:
        pwr_w = _to_float(_pick(json_metrics, "finish__power__internal__total"))
        internal_power_mw = (pwr_w * 1000.0) if pwr_w is not None else None
    switching_power_mw = rpt_metrics["switching_power_mw"]
    if switching_power_mw is None:
        pwr_w = _to_float(_pick(json_metrics, "finish__power__switching__total"))
        switching_power_mw = (pwr_w * 1000.0) if pwr_w is not None else None
    leakage_power_mw = rpt_metrics["leakage_power_mw"]
    if leakage_power_mw is None:
        pwr_w = _to_float(_pick(json_metrics, "finish__power__leakage__total"))
        leakage_power_mw = (pwr_w * 1000.0) if pwr_w is not None else None

    instance_count = _to_int(
        _pick(
            json_metrics,
            "finish__design__instance__count",
            "finish__design__instance__count__stdcell",
            "detailedroute__design__instance__count",
        )
    )

    return {
        "label": label,
        "clk_period_ns": resolved_clk,
        "target_freq_mhz": round(target_freq_mhz, 2) if target_freq_mhz is not None else None,
        "setup_wns_ns": setup_wns,
        "setup_tns_ns": setup_tns,
        "setup_startpoint": rpt_metrics["setup_startpoint"],
        "setup_endpoint": rpt_metrics["setup_endpoint"],
        "setup_arrival_ns": rpt_metrics["setup_arrival_ns"],
        "setup_required_ns": rpt_metrics["setup_required_ns"],
        "hold_wns_ns": hold_wns,
        "hold_tns_ns": hold_tns,
        "hold_startpoint": rpt_metrics["hold_startpoint"],
        "hold_endpoint": rpt_metrics["hold_endpoint"],
        "effective_period_ns": round(effective_period_ns, 4) if effective_period_ns is not None else None,
        "effective_fmax_mhz": round(effective_fmax_mhz, 2) if effective_fmax_mhz is not None else None,
        "die_area_um2": die_area,
        "core_area_um2": core_area,
        "stdcell_area_um2": stdcell_area,
        "macro_area_um2": macro_area,
        "core_util_pct": round(core_util_pct, 2) if core_util_pct is not None else None,
        "instance_count": instance_count,
        "wirelength_um": wirelength_um,
        "drc_count": drc_count,
        "internal_power_mw": round(internal_power_mw, 4) if internal_power_mw is not None else None,
        "switching_power_mw": round(switching_power_mw, 4) if switching_power_mw is not None else None,
        "leakage_power_mw": round(leakage_power_mw, 4) if leakage_power_mw is not None else None,
        "total_power_mw": round(total_power_mw, 4) if total_power_mw is not None else None,
    }


def _fmt_num(value: float | int | None, digits: int = 2) -> str:
    if value is None:
        return "—"
    if isinstance(value, int):
        return f"{value:,}"
    return f"{value:,.{digits}f}"


def render_markdown_table(records: list[dict[str, Any]]) -> str:
    headers = [
        "Run",
        "T_clk (ns)",
        "Setup WNS (ns)",
        "Hold WNS (ns)",
        "Eff. Fmax (MHz)",
        "Setup Crit Path (start -> end)",
        "Die / Core / Stdcell (um^2)",
        "WL (um)",
        "DRC",
        "Power (mW)",
    ]
    sep = [":---", "---:", "---:", "---:", "---:", ":---", "---:", "---:", "---:", "---:"]
    rows = [
        "| " + " | ".join(headers) + " |",
        "| " + " | ".join(sep) + " |",
    ]
    for r in records:
        sp = r["setup_startpoint"] or "—"
        ep = r["setup_endpoint"] or "—"
        crit = f"`{sp}` -> `{ep}`" if (r["setup_startpoint"] or r["setup_endpoint"]) else "—"
        area = f"{_fmt_num(r['die_area_um2'], 0)} / {_fmt_num(r['core_area_um2'], 0)} / {_fmt_num(r['stdcell_area_um2'], 1)}"
        rows.append(
            "| "
            + " | ".join(
                [
                    f"`{r['label']}`",
                    _fmt_num(r["clk_period_ns"], 3),
                    _fmt_num(r["setup_wns_ns"], 3),
                    _fmt_num(r["hold_wns_ns"], 3),
                    _fmt_num(r["effective_fmax_mhz"], 1),
                    crit,
                    area,
                    _fmt_num(r["wirelength_um"], 0),
                    _fmt_num(r["drc_count"], 0),
                    _fmt_num(r["total_power_mw"], 3),
                ]
            )
            + " |"
        )
    return "\n".join(rows) + "\n"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Parse ORFS logs/*.json and reports/6_finish.rpt into JSON and Markdown."
    )
    parser.add_argument(
        "--run-dir",
        action="append",
        default=[],
        help="ORFS run directory containing logs/ and reports/ (repeatable).",
    )
    parser.add_argument("--logs-dir", default=None, help="Explicit logs directory for a single run.")
    parser.add_argument("--report", default=None, help="Explicit reports/6_finish.rpt path for a single run.")
    parser.add_argument("--label", default=None, help="Label for single-run mode.")
    parser.add_argument(
        "--clk-period-ns",
        type=float,
        default=None,
        help="Clock period override in ns (for effective Fmax calculation).",
    )
    parser.add_argument("--json-out", default=None, help="Optional path to write structured JSON output.")
    parser.add_argument("--md-out", default=None, help="Optional path to write Markdown table output.")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    records: list[dict[str, Any]] = []
    if args.run_dir:
        for raw_dir in args.run_dir:
            run_path = Path(raw_dir)
            label = args.label if (args.label and len(args.run_dir) == 1) else run_path.name
            records.append(
                parse_run(
                    label=label,
                    run_dir=run_path,
                    logs_dir=None,
                    report_path=None,
                    clk_period_ns=args.clk_period_ns,
                )
            )
    elif args.logs_dir or args.report:
        logs_path = Path(args.logs_dir) if args.logs_dir else None
        report_path = Path(args.report) if args.report else None
        label = args.label or (report_path.parent.parent.name if report_path else "run")
        records.append(
            parse_run(
                label=label,
                run_dir=None,
                logs_dir=logs_path,
                report_path=report_path,
                clk_period_ns=args.clk_period_ns,
            )
        )
    else:
        parser.error("Provide at least one --run-dir, or --logs-dir / --report.")

    md = render_markdown_table(records)
    if args.json_out:
        out_json = Path(args.json_out)
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps({"runs": records}, indent=2) + "\n", encoding="utf-8", newline="\n")
    if args.md_out:
        out_md = Path(args.md_out)
        out_md.parent.mkdir(parents=True, exist_ok=True)
        out_md.write_text(md, encoding="utf-8", newline="\n")

    sys.stdout.write(md)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
