#!/usr/bin/env python3
"""Count exact bit toggles inside a VCD file (post-$dumpvars, pre-$dumpoff)."""

import sys


def count_vcd_toggles(vcd_path: str) -> tuple[int, int]:
    prev: dict[str, str] = {}
    toggles = 0
    in_dump = False

    with open(vcd_path, "r", encoding="utf-8", errors="ignore") as f:
        for raw in f:
            line = raw.strip()
            if not line:
                continue
            if not in_dump:
                if line.startswith("$enddefinitions"):
                    in_dump = True
                continue
            if line[0] == "#" or line[0] == "$":
                continue
            c = line[0]
            if c in ("0", "1", "x", "X", "z", "Z"):
                sym = line[1:]
                val = c.lower()
                old = prev.get(sym)
                if old is not None and old in ("0", "1") and val in ("0", "1") and old != val:
                    toggles += 1
                prev[sym] = val
            elif c in ("b", "B"):
                parts = line[1:].split()
                if len(parts) == 2:
                    val, sym = parts[0].lower(), parts[1]
                    old = prev.get(sym)
                    if old is not None:
                        mlen = max(len(old), len(val))
                        o_pad = old.rjust(mlen, "0")
                        v_pad = val.rjust(mlen, "0")
                        for a, b in zip(o_pad, v_pad):
                            if a in ("0", "1") and b in ("0", "1") and a != b:
                                toggles += 1
                    prev[sym] = val
    return toggles, len(prev)


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: vcd_toggle.py <file.vcd> [retired_insts]", file=sys.stderr)
        return 2
    vcd_path = sys.argv[1]
    retired = int(sys.argv[2]) if len(sys.argv) >= 3 else 200
    toggles, signals = count_vcd_toggles(vcd_path)
    per_inst = toggles / retired if retired > 0 else 0.0
    print(f"VCD={vcd_path} | Signals={signals} | ActiveToggles={toggles} | TogglesPerInst={per_inst:.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
