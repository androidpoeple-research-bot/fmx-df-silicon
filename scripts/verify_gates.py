#!/usr/bin/env python3
"""Fail-closed mechanical gates and monotonic ratchets for FMX-DF Silicon."""

from __future__ import annotations

import argparse
import pathlib
import py_compile
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent

# Monotonic simulation contracts: (max_cycles, min_ipc, expected_irqs)
SIM_RATCHETS: dict[str, tuple[int, float, int]] = {
    "nano-s0": (109, 1.830, 0),
    "pro-s0": (109, 1.830, 0),
    "pro-s1-dsp-fp32": (158, 1.260, 0),
    "pro-s2-div-irq": (363, 0.550, 10),
    "ultra-s0-dram": (622, 0.320, 0),
    "ultra-s1-dma": (125, 1.595, 0),
    "ultra-s2-branch": (142, 1.405, 0),
}

# Monotonic synthesis ratchets: (max_cmos2_cells, max_ltp_depth)
SYNTH_RATCHETS: dict[str, tuple[int, int]] = {
    "fmx_nano": (65000, 92),
    "fmx_pro": (108000, 93),
    "fmx_ultra": (190000, 140),
}

TEXT_EXTS = {".v", ".sv", ".vh", ".py", ".ys", ".sh", ".yml", ".yaml", ".md", ".json"}
SHA_RE = re.compile(r"uses:\s*[^@\s]+@([0-9a-f]{40})\b")
USES_RE = re.compile(r"^\s*-?\s*uses:\s*(\S+)")


def fail(msg: str) -> None:
    print(f"[GATE FAIL] {msg}", file=sys.stderr)


def check_hygiene() -> int:
    errors = 0

    # 1. Forbid root TODO.md
    if (ROOT / "TODO.md").exists():
        fail("Root TODO.md is forbidden; track tasks in GitHub Issues or ADRs.")
        errors += 1

    # 2. Enforce LF line endings on tracked text files
    for path in ROOT.rglob("*"):
        if not path.is_file():
            continue
        if any(part in {".git", "out", "build_verilator", "__pycache__"} for part in path.parts):
            continue
        if path.suffix in TEXT_EXTS or path.name in {".gitattributes", ".editorconfig"}:
            data = path.read_bytes()
            if b"\r\n" in data:
                fail(f"CRLF detected in {path.relative_to(ROOT)} (LF required).")
                errors += 1

    # 3. Compile-check all Python scripts
    for py_file in (ROOT / "scripts").glob("*.py"):
        try:
            py_compile.compile(str(py_file), doraise=True)
        except py_compile.PyCompileError as exc:
            fail(f"Python syntax error in {py_file.relative_to(ROOT)}: {exc}")
            errors += 1

    # 4. Supply-chain SHA pinning & minimal permissions in workflows
    wf_dir = ROOT / ".github" / "workflows"
    for wf in sorted(wf_dir.glob("*.yml")):
        text = wf.read_text(encoding="utf-8")
        if "permissions:" not in text or "contents: read" not in text:
            fail(f"{wf.relative_to(ROOT)} must declare minimal 'permissions: contents: read'.")
            errors += 1
        for lineno, line in enumerate(text.splitlines(), start=1):
            m = USES_RE.match(line)
            if m and not SHA_RE.search(line):
                fail(
                    f"{wf.relative_to(ROOT)}:{lineno} action '{m.group(1)}' "
                    "is not pinned to a 40-char commit SHA."
                )
                errors += 1

    if errors == 0:
        print("[GATE PASS] Repository hygiene, LF endings, Python syntax, and workflow SHA pinning verified.")
        return 0
    return 1


def check_sim(label: str, log_path: pathlib.Path) -> int:
    if label not in SIM_RATCHETS:
        fail(f"Unknown simulation label '{label}'.")
        return 1
    max_cyc, min_ipc, exp_irq = SIM_RATCHETS[label]
    text = log_path.read_text(encoding="utf-8", errors="ignore")
    m = re.search(
        r"Retired=(\d+)\s*\|\s*Cycles=(\d+)\s*\|\s*IPC=([0-9.]+)\s*\|\s*IRQs=(\d+)\s*\|\s*Mispr=(\d+)\s*\|\s*OOB=(\d+)",
        text,
    )
    if not m:
        fail(f"Could not parse simulation summary in {log_path}.")
        return 1

    retired, cycles, ipc, irqs, mispr, oob = (
        int(m.group(1)),
        int(m.group(2)),
        float(m.group(3)),
        int(m.group(4)),
        int(m.group(5)),
        int(m.group(6)),
    )

    errors = 0
    if retired != 200:
        fail(f"{label}: Retired={retired} != 200")
        errors += 1
    if oob != 0:
        fail(f"{label}: OOB={oob} != 0 (hardware arena violation)")
        errors += 1
    if cycles > max_cyc:
        fail(f"{label}: Cycles={cycles} exceeds ratchet max {max_cyc}")
        errors += 1
    if ipc < min_ipc:
        fail(f"{label}: IPC={ipc:.3f} below ratchet min {min_ipc:.3f}")
        errors += 1
    if irqs != exp_irq:
        fail(f"{label}: IRQs={irqs} != expected {exp_irq}")
        errors += 1

    if errors == 0:
        print(
            f"[GATE PASS] Sim {label}: Retired={retired}, Cycles={cycles}<={max_cyc}, "
            f"IPC={ipc:.3f}>={min_ipc:.3f}, IRQs={irqs}, Mispr={mispr}, OOB={oob}"
        )
        return 0
    return 1


def check_synth(top: str, cmos2_log: pathlib.Path) -> int:
    if top not in SYNTH_RATCHETS:
        fail(f"Unknown synthesis top '{top}'.")
        return 1
    max_cells, max_ltp = SYNTH_RATCHETS[top]
    text = cmos2_log.read_text(encoding="utf-8", errors="ignore")

    cells_matches = re.findall(r"Number of cells:\s+(\d+)", text)
    ltp_match = re.search(r"Longest topological path in \w+ \(length=(\d+)\):", text)
    if not cells_matches or not ltp_match:
        fail(f"Could not parse CMOS2 cells/ltp in {cmos2_log}.")
        return 1

    cells = int(cells_matches[-1])
    ltp = int(ltp_match.group(1))

    errors = 0
    if cells > max_cells:
        fail(f"{top}: CMOS2 cells={cells} exceeds ratchet max {max_cells}")
        errors += 1
    if ltp > max_ltp:
        fail(f"{top}: Longest topological path={ltp} exceeds ratchet max {max_ltp}")
        errors += 1

    if errors == 0:
        print(f"[GATE PASS] Synth {top}: CMOS2 cells={cells}<={max_cells}, ltp={ltp}<={max_ltp}")
        return 0
    return 1


def main() -> int:
    parser = argparse.ArgumentParser(description="FMX-DF Silicon mechanical gate checker")
    parser.add_argument("--hygiene", action="store_true", help="Run repository hygiene and SHA-pinning gates")
    parser.add_argument("--sim", nargs=2, metavar=("LABEL", "LOG_PATH"), help="Verify simulation log against ratchets")
    parser.add_argument("--synth", nargs=2, metavar=("TOP", "CMOS2_LOG"), help="Verify synthesis log against ratchets")
    args = parser.parse_args()

    rc = 0
    ran = False
    if args.hygiene:
        ran = True
        rc |= check_hygiene()
    if args.sim:
        ran = True
        rc |= check_sim(args.sim[0], pathlib.Path(args.sim[1]))
    if args.synth:
        ran = True
        rc |= check_synth(args.synth[0], pathlib.Path(args.synth[1]))
    if not ran:
        parser.print_help()
        return 2
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
