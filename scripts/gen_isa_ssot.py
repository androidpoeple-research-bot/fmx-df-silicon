#!/usr/bin/env python3
"""Generate and validate FMX-DF v2 ISA SSOT artifacts from spec/fmx_isa_v2.json.

Zero third-party dependencies (pure Python stdlib).

Outputs:
  - rtl/v2/fmx_v2_isa_defs.vh   (strict Verilog-2005 localparam include)
  - tools/fmx_v2_defs.py        (Python constants imported by v2 ISS)
  - docs/isa_v2_table.md        (Markdown reference tables, <= 3 columns)

Usage:
  python3 scripts/gen_isa_ssot.py          # regenerate all outputs
  python3 scripts/gen_isa_ssot.py --check  # validate spec + verify no drift
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_SPEC = REPO_ROOT / "spec" / "fmx_isa_v2.json"
OUT_VERILOG = REPO_ROOT / "rtl" / "v2" / "fmx_v2_isa_defs.vh"
OUT_PYTHON = REPO_ROOT / "tools" / "fmx_v2_defs.py"
OUT_DOCS = REPO_ROOT / "docs" / "isa_v2_table.md"


def parse_int(val: Any) -> int:
    if isinstance(val, int):
        return val
    if isinstance(val, str):
        return int(val.replace("_", ""), 0)
    raise ValueError(f"Cannot parse integer from {val!r}")


def validate_spec(spec: Dict[str, Any]) -> None:
    """Validate bit widths, uniqueness, and non-overlapping memory map."""
    # Opcodes & funct3 uniqueness
    seen_opcodes: Dict[int, str] = {}
    for key, op in spec["opcodes"].items():
        ov = parse_int(op["value"])
        if not (0 <= ov < (1 << 7)):
            raise ValueError(f"Opcode {key} value {ov:#x} out of 7-bit range")
        if ov in seen_opcodes:
            raise ValueError(f"Duplicate opcode {ov:#x}: {seen_opcodes[ov]} vs {key}")
        seen_opcodes[ov] = key
        seen_f3: Dict[int, str] = {}
        for inst in op["instructions"]:
            f3 = parse_int(inst["funct3"])
            if not (0 <= f3 < 8):
                raise ValueError(f"{inst['name']} funct3 {f3} out of 3-bit range")
            if f3 in seen_f3:
                raise ValueError(f"Duplicate funct3 {f3} in {key}: {seen_f3[f3]} vs {inst['name']}")
            seen_f3[f3] = inst["name"]

    # ALU ops uniqueness and 5-bit width
    seen_alu: Dict[int, str] = {}
    for alu in spec["alu_ops"]:
        v = parse_int(alu["value"])
        if not (0 <= v < 32):
            raise ValueError(f"ALU op {alu['name']} value {v} out of 5-bit range")
        if v in seen_alu:
            raise ValueError(f"Duplicate ALU op value {v}: {seen_alu[v]} vs {alu['name']}")
        seen_alu[v] = alu["name"]

    # CSR uniqueness and 12-bit width
    seen_csr: Dict[int, str] = {}
    for csr in spec["csrs"]:
        addr = parse_int(csr["addr"])
        if not (0 <= addr < (1 << 12)):
            raise ValueError(f"CSR {csr['name']} addr {addr:#x} out of 12-bit range")
        if addr in seen_csr:
            raise ValueError(f"Duplicate CSR addr {addr:#x}: {seen_csr[addr]} vs {csr['name']}")
        seen_csr[addr] = csr["name"]

    # Trap causes uniqueness
    seen_cause: Dict[int, str] = {}
    for cause in spec["causes"]:
        c = parse_int(cause["code"])
        if not (0 <= c < (1 << 32)):
            raise ValueError(f"Cause {cause['name']} code {c:#x} out of 32-bit range")
        if c in seen_cause:
            raise ValueError(f"Duplicate cause {c:#x}: {seen_cause[c]} vs {cause['name']}")
        seen_cause[c] = cause["name"]

    # NoC status uniqueness and 3-bit width
    seen_noc: Dict[int, str] = {}
    for st in spec["noc_status"]:
        c = parse_int(st["code"])
        if not (0 <= c < 8):
            raise ValueError(f"NoC status {st['name']} code {c} out of 3-bit range")
        if c in seen_noc:
            raise ValueError(f"Duplicate NoC status {c}: {seen_noc[c]} vs {st['name']}")
        seen_noc[c] = st["name"]

    # Memory map non-overlap check
    validate_memory_map(spec["memory_map"])


def validate_memory_map(regions: List[Dict[str, Any]]) -> None:
    """Raise ValueError if any memory region is malformed or overlaps another."""
    parsed: List[Tuple[int, int, str]] = []
    for r in regions:
        base = parse_int(r["base"])
        end = parse_int(r["end"])
        name = r["name"]
        if not (0 <= base <= end <= 0xFFFFFFFF):
            raise ValueError(f"Memory region {name} invalid bounds: {base:#010x}..{end:#010x}")
        parsed.append((base, end, name))

    parsed.sort(key=lambda item: item[0])
    for i in range(1, len(parsed)):
        prev_base, prev_end, prev_name = parsed[i - 1]
        cur_base, cur_end, cur_name = parsed[i]
        if cur_base <= prev_end:
            raise ValueError(
                f"Memory map overlap between {prev_name} ({prev_base:#010x}..{prev_end:#010x}) "
                f"and {cur_name} ({cur_base:#010x}..{cur_end:#010x})"
            )


def fmt_hex32(val: int) -> str:
    return f"0x{val:08X}"


def fmt_vh_hex32(val: int) -> str:
    hi = (val >> 16) & 0xFFFF
    lo = val & 0xFFFF
    return f"32'h{hi:04X}_{lo:04X}"


def render_verilog(spec: Dict[str, Any]) -> str:
    lines: List[str] = [
        "// AUTO-GENERATED by scripts/gen_isa_ssot.py from spec/fmx_isa_v2.json",
        "// DO NOT EDIT MANUALLY. Run: python3 scripts/gen_isa_ssot.py",
        "// Strict Verilog-2005 localparam include (zero SystemVerilog constructs).",
        "",
        "`ifndef FMX_V2_ISA_DEFS_VH",
        "`define FMX_V2_ISA_DEFS_VH",
        "",
        "// Epoch constants",
        f"localparam [15:0] FMX_EPOCH_RESET = 16'd{parse_int(spec['epoch']['reset_value'])};",
        f"localparam [15:0] FMX_EPOCH_MIN   = 16'd{parse_int(spec['epoch']['min_valid'])};",
        f"localparam [15:0] FMX_EPOCH_MAX   = 16'h{parse_int(spec['epoch']['max_valid']):04X};",
        f"localparam [15:0] FMX_EPOCH_WRAP  = 16'd{parse_int(spec['epoch']['wrap_target'])};",
        "",
        "// Custom opcodes (7-bit)",
    ]
    for key in ("custom_0", "custom_1"):
        op = spec["opcodes"][key]
        lines.append(f"localparam [6:0] {op['name']:<12s} = 7'b{op['binary']}; // {op['value']}")
    lines.append("")

    for key in ("custom_0", "custom_1"):
        op = spec["opcodes"][key]
        lines.append(f"// {key} funct3 encodings")
        for inst in op["instructions"]:
            lines.append(f"localparam [2:0] {inst['macro']:<22s} = 3'b{inst['funct3_bin']}; // {inst['name']}")
        lines.append("")

    lines.append("// ALU opcodes (5-bit)")
    for alu in spec["alu_ops"]:
        lines.append(f"localparam [4:0] {alu['name']:<16s} = 5'd{parse_int(alu['value'])};")
    lines.append("")

    lines.append("// CSR addresses (12-bit)")
    for csr in spec["csrs"]:
        addr = parse_int(csr["addr"])
        lines.append(f"localparam [11:0] {csr['name']:<18s} = 12'h{addr:03X};")
    lines.append("")

    lines.append("// CSR reset values (32-bit)")
    for csr in spec["csrs"]:
        rst = parse_int(csr["reset"])
        lines.append(f"localparam [31:0] {csr['name'] + '_RST':<22s} = {fmt_vh_hex32(rst)};")
    lines.append("")

    lines.append("// Trap cause codes (32-bit)")
    for cause in spec["causes"]:
        code = parse_int(cause["code"])
        lines.append(f"localparam [31:0] {cause['name']:<22s} = {fmt_vh_hex32(code)};")
    lines.append("")

    lines.append("// Cap-NoC status codes (3-bit)")
    for st in spec["noc_status"]:
        code = parse_int(st["code"])
        lines.append(f"localparam [2:0] {st['name']:<28s} = 3'd{code};")
    lines.append("")

    lines.append("// Canonical SoC v2 memory map (32-bit inclusive bounds)")
    for r in spec["memory_map"]:
        base = parse_int(r["base"])
        end = parse_int(r["end"])
        lines.append(f"localparam [31:0] {r['macro'] + '_BASE':<19s} = {fmt_vh_hex32(base)};")
        lines.append(f"localparam [31:0] {r['macro'] + '_END':<19s} = {fmt_vh_hex32(end)};")
    lines.extend(["", "`endif // FMX_V2_ISA_DEFS_VH", ""])
    return "\n".join(lines)


def render_python(spec: Dict[str, Any]) -> str:
    lines: List[str] = [
        '"""AUTO-GENERATED by scripts/gen_isa_ssot.py from spec/fmx_isa_v2.json.',
        "",
        "DO NOT EDIT MANUALLY. Run: python3 scripts/gen_isa_ssot.py",
        '"""',
        "",
        f"SCHEMA_VERSION = {spec['schema_version']!r}",
        f"RELEASE_TAG = {spec['release_tag']!r}",
        "",
        "# Epoch invariants",
        f"FMX_EPOCH_RESET = {parse_int(spec['epoch']['reset_value'])}",
        f"FMX_EPOCH_MIN = {parse_int(spec['epoch']['min_valid'])}",
        f"FMX_EPOCH_MAX = 0x{parse_int(spec['epoch']['max_valid']):04X}",
        f"FMX_EPOCH_WRAP = {parse_int(spec['epoch']['wrap_target'])}",
        "",
        "# Custom opcodes",
    ]
    for key in ("custom_0", "custom_1"):
        op = spec["opcodes"][key]
        lines.append(f"{op['name']} = 0x{parse_int(op['value']):02X}")
    lines.append("")

    lines.append("# funct3 encodings")
    for key in ("custom_0", "custom_1"):
        for inst in spec["opcodes"][key]["instructions"]:
            lines.append(f"{inst['macro']} = {parse_int(inst['funct3'])}")
    lines.append("")

    lines.append("# ALU opcodes")
    for alu in spec["alu_ops"]:
        lines.append(f"{alu['name']} = {parse_int(alu['value'])}")
    lines.append("")

    lines.append("# CSR addresses")
    for csr in spec["csrs"]:
        lines.append(f"{csr['name']} = 0x{parse_int(csr['addr']):03X}")
    lines.append("")

    lines.append("# CSR reset values")
    lines.append("CSR_RESET_VALUES = {")
    for csr in spec["csrs"]:
        lines.append(f"    {csr['name']}: {fmt_hex32(parse_int(csr['reset']))},")
    lines.append("}")
    lines.append("")

    lines.append("# Trap cause codes")
    for cause in spec["causes"]:
        lines.append(f"{cause['name']} = 0x{parse_int(cause['code']):02X}")
    lines.append("")

    lines.append("# Cap-NoC status codes")
    for st in spec["noc_status"]:
        lines.append(f"{st['name']} = {parse_int(st['code'])}")
    lines.append("")

    lines.append("# Canonical SoC v2 memory map (name -> (base, end) inclusive)")
    for r in spec["memory_map"]:
        lines.append(f"{r['macro']}_BASE = {fmt_hex32(parse_int(r['base']))}")
        lines.append(f"{r['macro']}_END = {fmt_hex32(parse_int(r['end']))}")
    lines.append("")
    lines.append("SOC_V2_MEMORY_MAP = {")
    for r in spec["memory_map"]:
        lines.append(f"    {r['name']!r}: ({r['macro']}_BASE, {r['macro']}_END),")
    lines.append("}")
    lines.append("")
    return "\n".join(lines)


def render_docs(spec: Dict[str, Any]) -> str:
    lines: List[str] = [
        "# FMX-DF v2 ISA SSOT Reference Table",
        "",
        f"Auto-generated from `spec/fmx_isa_v2.json` (`{spec['release_tag']}`). Do not edit manually.",
        "",
        "## Custom-0 (`opcode = 0x0B` / `7'b0001011`)",
        "",
        "| Instruction | `funct3` | Summary |",
        "|---|---|---|",
    ]
    for inst in spec["opcodes"]["custom_0"]["instructions"]:
        lines.append(f"| `{inst['name']}` | `3'b{inst['funct3_bin']}` | {inst['summary']} |")

    lines.extend([
        "",
        "## Custom-1 (`opcode = 0x2B` / `7'b0101011`)",
        "",
        "| Instruction | `funct3` | Summary |",
        "|---|---|---|",
    ])
    for inst in spec["opcodes"]["custom_1"]["instructions"]:
        lines.append(f"| `{inst['name']}` | `3'b{inst['funct3_bin']}` | {inst['summary']} |")

    lines.extend([
        "",
        "## ALU Opcodes (5-bit)",
        "",
        "| Name | Value | Group |",
        "|---|---|---|",
    ])
    for alu in spec["alu_ops"]:
        lines.append(f"| `{alu['name']}` | `{parse_int(alu['value'])}` | {alu['group']} |")

    lines.extend([
        "",
        "## CSR Addresses (12-bit)",
        "",
        "| Name | Address | Description |",
        "|---|---|---|",
    ])
    for csr in spec["csrs"]:
        addr = parse_int(csr["addr"])
        lines.append(f"| `{csr['name']}` | `0x{addr:03X}` | {csr['desc']} |")

    lines.extend([
        "",
        "## Trap Causes (`mcause`)",
        "",
        "| Name | Code | Description |",
        "|---|---|---|",
    ])
    for cause in spec["causes"]:
        code = parse_int(cause["code"])
        lines.append(f"| `{cause['name']}` | `0x{code:02X}` | {cause['desc']} |")

    lines.extend([
        "",
        "## Cap-NoC Status Codes",
        "",
        "| Name | Code | Description |",
        "|---|---|---|",
    ])
    for st in spec["noc_status"]:
        lines.append(f"| `{st['name']}` | `{parse_int(st['code'])}` | {st['desc']} |")

    lines.extend([
        "",
        "## SoC v2 Memory Map",
        "",
        "| Region | Range (Inclusive) | Description |",
        "|---|---|---|",
    ])
    for r in spec["memory_map"]:
        base = parse_int(r["base"])
        end = parse_int(r["end"])
        lines.append(f"| `{r['name']}` | `0x{base:08X}..0x{end:08X}` | {r['desc']} |")
    lines.append("")
    return "\n".join(lines)


def main(argv: List[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Generate/check FMX-DF v2 ISA SSOT artifacts")
    parser.add_argument("--spec", type=Path, default=DEFAULT_SPEC, help="Path to spec JSON file")
    parser.add_argument("--check", action="store_true", help="Fail if any generated file drifts or spec is invalid")
    args = parser.parse_args(argv)

    spec = json.loads(args.spec.read_text(encoding="utf-8"))
    validate_spec(spec)

    targets = [
        (OUT_VERILOG, render_verilog(spec)),
        (OUT_PYTHON, render_python(spec)),
        (OUT_DOCS, render_docs(spec)),
    ]

    if args.check:
        drifted: List[str] = []
        for path, expected in targets:
            if not path.exists():
                drifted.append(f"{path} (missing)")
            elif path.read_text(encoding="utf-8") != expected:
                drifted.append(f"{path} (content drift)")
        if drifted:
            print("ISA SSOT check FAILED:", file=sys.stderr)
            for item in drifted:
                print(f"  - {item}", file=sys.stderr)
            return 1
        print("ISA SSOT check PASSED (all artifacts match spec/fmx_isa_v2.json)")
        return 0

    for path, content in targets:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content, encoding="utf-8", newline="\n")
        print(f"Generated {path.relative_to(REPO_ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
