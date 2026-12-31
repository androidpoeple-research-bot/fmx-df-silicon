#!/usr/bin/env python3
"""Zero-dependency FMX-DF ISA Assembler & Disassembler.

Matches the 32-bit instruction encoding implemented in rtl/fmx_df_family.v:
  [31:28] op   (4 bits)  - Opcode (OP_NOP=0 .. OP_BNE=12)
  [27:23] rd   (5 bits)  - Destination register (r0..r31)
  [22:18] rs1  (5 bits)  - Source register 1 (r0..r31)
  [17:13] rs2  (5 bits)  - Source register 2 (r0..r31)
  [12:0]  imm  (13 bits) - Immediate / shift amount / offset

Note: r0 is NOT hardwired to zero in fmx_df_family.v; all r0..r31 are
general-purpose registers initialized to 0 on reset.
"""

from __future__ import annotations

import argparse
import re
import sys
from typing import Dict, List, Optional, Tuple

OP_NOP = 0
OP_ADD = 1
OP_XOR = 2
OP_ROL = 3
OP_LOAD = 4
OP_STORE = 5
OP_ADDI = 6
OP_MUL = 7
OP_MAC = 8
OP_DIV = 9
OP_FADD = 10
OP_FMUL = 11
OP_BNE = 12

OPCODE_MAP: Dict[str, int] = {
    "NOP": OP_NOP,
    "ADD": OP_ADD,
    "XOR": OP_XOR,
    "ROL": OP_ROL,
    "LOAD": OP_LOAD,
    "STORE": OP_STORE,
    "ADDI": OP_ADDI,
    "MUL": OP_MUL,
    "MAC": OP_MAC,
    "DIV": OP_DIV,
    "FADD": OP_FADD,
    "FMUL": OP_FMUL,
    "BNE": OP_BNE,
}

OPCODE_NAMES: Dict[int, str] = {v: k for k, v in OPCODE_MAP.items()}

R_TYPE_OPS = {"ADD", "XOR", "MUL", "MAC", "DIV", "FADD", "FMUL"}

_MEM_OPERAND_RE = re.compile(r"^\s*([^\(\s]+)\s*\(\s*([rR]\d+)\s*\)\s*$")
_REG_RE = re.compile(r"^[rR](\d+)$")
_COMMENT_RE = re.compile(r"(//|;|#).*$")


def parse_reg(token: str, line_no: int) -> int:
    m = _REG_RE.match(token.strip())
    if not m:
        raise ValueError(f"Line {line_no}: expected register r0..r31, got '{token}'")
    idx = int(m.group(1))
    if not (0 <= idx <= 31):
        raise ValueError(f"Line {line_no}: register out of range r0..r31: '{token}'")
    return idx


def parse_imm(token: str, line_no: int) -> int:
    s = token.strip()
    try:
        return int(s, 0)
    except ValueError as exc:
        raise ValueError(f"Line {line_no}: invalid immediate '{token}'") from exc


def encode_inst(
    op: int, rd: int = 0, rs1: int = 0, rs2: int = 0, imm: int = 0
) -> int:
    if not (0 <= op <= 15):
        raise ValueError(f"Opcode out of 4-bit range: {op}")
    if not (0 <= rd <= 31):
        raise ValueError(f"rd out of 5-bit range: {rd}")
    if not (0 <= rs1 <= 31):
        raise ValueError(f"rs1 out of 5-bit range: {rs1}")
    if not (0 <= rs2 <= 31):
        raise ValueError(f"rs2 out of 5-bit range: {rs2}")
    imm13 = imm & 0x1FFF
    return ((op & 0xF) << 28) | ((rd & 0x1F) << 23) | ((rs1 & 0x1F) << 18) | ((rs2 & 0x1F) << 13) | imm13


def decode_fields(word: int) -> Tuple[int, int, int, int, int]:
    w = word & 0xFFFFFFFF
    op = (w >> 28) & 0xF
    rd = (w >> 23) & 0x1F
    rs1 = (w >> 18) & 0x1F
    rs2 = (w >> 13) & 0x1F
    imm = w & 0x1FFF
    return op, rd, rs1, rs2, imm


def sext13(imm: int) -> int:
    v = imm & 0x1FFF
    return v - 0x2000 if (v & 0x1000) else v


def _strip_comment(line: str) -> str:
    return _COMMENT_RE.sub("", line).strip()


def _split_operands(text: str) -> List[str]:
    if not text.strip():
        return []
    return [tok for tok in re.split(r"[,\s]+", text.strip()) if tok]


def assemble(source: str) -> List[int]:
    """Two-pass assembler from FMX-DF .s text to list of 32-bit words."""
    labels: Dict[str, int] = {}
    items: List[Tuple[int, str, str]] = []  # (line_no, mnemonic, operand_text)

    pc = 0
    for line_no, raw_line in enumerate(source.splitlines(), start=1):
        line = _strip_comment(raw_line)
        if not line:
            continue
        while ":" in line:
            lbl, rest = line.split(":", 1)
            lbl = lbl.strip()
            if not re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", lbl):
                raise ValueError(f"Line {line_no}: invalid label name '{lbl}'")
            if lbl in labels:
                raise ValueError(f"Line {line_no}: duplicate label '{lbl}'")
            labels[lbl] = pc
            line = rest.strip()
        if not line:
            continue
        parts = line.split(None, 1)
        mnem = parts[0].upper()
        ops_text = parts[1] if len(parts) > 1 else ""
        if mnem not in OPCODE_MAP:
            raise ValueError(f"Line {line_no}: unknown mnemonic '{parts[0]}'")
        items.append((line_no, mnem, ops_text))
        pc += 1

    words: List[int] = []
    for cur_pc, (line_no, mnem, ops_text) in enumerate(items):
        op = OPCODE_MAP[mnem]
        ops = _split_operands(ops_text)

        if mnem == "NOP":
            if ops:
                raise ValueError(f"Line {line_no}: NOP takes no operands")
            words.append(encode_inst(op))

        elif mnem in R_TYPE_OPS:
            if len(ops) != 3:
                raise ValueError(f"Line {line_no}: {mnem} expects 3 operands: rd, rs1, rs2")
            rd = parse_reg(ops[0], line_no)
            rs1 = parse_reg(ops[1], line_no)
            rs2 = parse_reg(ops[2], line_no)
            words.append(encode_inst(op, rd=rd, rs1=rs1, rs2=rs2))

        elif mnem == "ROL":
            if len(ops) != 3:
                raise ValueError(f"Line {line_no}: ROL expects 3 operands: rd, rs1, shamt")
            rd = parse_reg(ops[0], line_no)
            rs1 = parse_reg(ops[1], line_no)
            shamt = parse_imm(ops[2], line_no)
            if not (0 <= shamt <= 31):
                raise ValueError(f"Line {line_no}: ROL shift amount out of range 0..31: {shamt}")
            words.append(encode_inst(op, rd=rd, rs1=rs1, imm=shamt))

        elif mnem == "ADDI":
            if len(ops) != 3:
                raise ValueError(f"Line {line_no}: ADDI expects 3 operands: rd, rs1, imm")
            rd = parse_reg(ops[0], line_no)
            rs1 = parse_reg(ops[1], line_no)
            imm = parse_imm(ops[2], line_no)
            if not (-4096 <= imm <= 4095):
                raise ValueError(f"Line {line_no}: ADDI immediate out of signed 13-bit range: {imm}")
            words.append(encode_inst(op, rd=rd, rs1=rs1, imm=imm))

        elif mnem == "LOAD":
            if len(ops) == 2:
                rd = parse_reg(ops[0], line_no)
                m = _MEM_OPERAND_RE.match(ops[1])
                if not m:
                    raise ValueError(f"Line {line_no}: expected imm(rs1), got '{ops[1]}'")
                imm = parse_imm(m.group(1), line_no)
                rs1 = parse_reg(m.group(2), line_no)
            elif len(ops) == 3:
                rd = parse_reg(ops[0], line_no)
                rs1 = parse_reg(ops[1], line_no)
                imm = parse_imm(ops[2], line_no)
            else:
                raise ValueError(
                    f"Line {line_no}: LOAD expects 'rd, rs1, imm' or 'rd, imm(rs1)'"
                )
            if not (0 <= imm <= 8191):
                raise ValueError(f"Line {line_no}: LOAD offset out of unsigned 13-bit range: {imm}")
            words.append(encode_inst(op, rd=rd, rs1=rs1, imm=imm))

        elif mnem == "STORE":
            if len(ops) == 2:
                # STORE rs2, imm(rs1)
                rs2 = parse_reg(ops[0], line_no)
                m = _MEM_OPERAND_RE.match(ops[1])
                if not m:
                    raise ValueError(f"Line {line_no}: expected imm(rs1), got '{ops[1]}'")
                imm = parse_imm(m.group(1), line_no)
                rs1 = parse_reg(m.group(2), line_no)
            elif len(ops) == 3:
                # STORE rs1, rs2, imm  (base, data, offset)
                rs1 = parse_reg(ops[0], line_no)
                rs2 = parse_reg(ops[1], line_no)
                imm = parse_imm(ops[2], line_no)
            else:
                raise ValueError(
                    f"Line {line_no}: STORE expects 'rs1, rs2, imm' or 'rs2, imm(rs1)'"
                )
            if not (0 <= imm <= 8191):
                raise ValueError(f"Line {line_no}: STORE offset out of unsigned 13-bit range: {imm}")
            words.append(encode_inst(op, rd=0, rs1=rs1, rs2=rs2, imm=imm))

        elif mnem == "BNE":
            if len(ops) != 3:
                raise ValueError(f"Line {line_no}: BNE expects 3 operands: rs1, rs2, target")
            rs1 = parse_reg(ops[0], line_no)
            rs2 = parse_reg(ops[1], line_no)
            target = ops[2]
            if target in labels:
                off = labels[target] - cur_pc
            else:
                off = parse_imm(target, line_no)
            if not (-4096 <= off <= 4095):
                raise ValueError(f"Line {line_no}: BNE offset out of signed 13-bit range: {off}")
            words.append(encode_inst(op, rd=0, rs1=rs1, rs2=rs2, imm=off))

    return words


def disassemble_word(word: int) -> str:
    """Disassemble a single 32-bit FMX-DF instruction word."""
    op, rd, rs1, rs2, imm = decode_fields(word)
    mnem = OPCODE_NAMES.get(op)
    if mnem is None:
        return f"; UNKNOWN_OP_{op} (0x{word & 0xFFFFFFFF:08X})"
    if mnem == "NOP":
        return "NOP"
    if mnem in R_TYPE_OPS:
        return f"{mnem} r{rd}, r{rs1}, r{rs2}"
    if mnem == "ROL":
        return f"ROL r{rd}, r{rs1}, {imm & 0x1F}"
    if mnem == "ADDI":
        return f"ADDI r{rd}, r{rs1}, {sext13(imm)}"
    if mnem == "LOAD":
        return f"LOAD r{rd}, r{rs1}, {imm}"
    if mnem == "STORE":
        return f"STORE r{rs1}, r{rs2}, {imm}"
    if mnem == "BNE":
        return f"BNE r{rs1}, r{rs2}, {sext13(imm)}"
    raise AssertionError(f"Unhandled opcode {mnem}")


def disassemble(words: List[int]) -> str:
    return "\n".join(disassemble_word(w) for w in words) + ("\n" if words else "")


def read_hex(text: str) -> List[int]:
    words: List[int] = []
    for line_no, raw_line in enumerate(text.splitlines(), start=1):
        line = _strip_comment(raw_line)
        if not line:
            continue
        if line.startswith("@"):
            continue
        try:
            words.append(int(line, 16) & 0xFFFFFFFF)
        except ValueError as exc:
            raise ValueError(f"Line {line_no}: invalid hex word '{line}'") from exc
    return words


def format_hex(words: List[int]) -> str:
    return "\n".join(f"{w & 0xFFFFFFFF:08X}" for w in words) + ("\n" if words else "")


def run_self_test() -> int:
    """Bit-for-bit RTL encoding & round-trip self-test."""
    # 1. Exact opcode IDs matching rtl/fmx_df_family.v localparams
    expected_ops = {
        "NOP": 0, "ADD": 1, "XOR": 2, "ROL": 3, "LOAD": 4, "STORE": 5,
        "ADDI": 6, "MUL": 7, "MAC": 8, "DIV": 9, "FADD": 10, "FMUL": 11, "BNE": 12,
    }
    assert OPCODE_MAP == expected_ops, f"Opcode mismatch: {OPCODE_MAP}"

    # 2. Match exact bit vectors constructed in tb/tb_fmx_family.v
    vectors: List[Tuple[str, int]] = [
        ("NOP", (0 << 28)),
        ("LOAD r24, r31, 0", (4 << 28) | (24 << 23) | (31 << 18) | (0 << 13) | 0),
        ("LOAD r28, 1(r31)", (4 << 28) | (28 << 23) | (31 << 18) | (0 << 13) | 1),
        ("ADDI r0, r0, 5", (6 << 28) | (0 << 23) | (0 << 18) | (0 << 13) | 5),
        ("ADDI r3, r4, -1", (6 << 28) | (3 << 23) | (4 << 18) | (0 << 13) | 0x1FFF),
        ("ADDI r3, r4, -4096", (6 << 28) | (3 << 23) | (4 << 18) | (0 << 13) | 0x1000),
        ("ADDI r3, r4, 4095", (6 << 28) | (3 << 23) | (4 << 18) | (0 << 13) | 0x0FFF),
        ("ROL r2, r0, 7", (3 << 28) | (2 << 23) | (0 << 18) | (0 << 13) | 7),
        ("ROL r3, r1, 31", (3 << 28) | (3 << 23) | (1 << 18) | (0 << 13) | 31),
        ("XOR r4, r2, r3", (2 << 28) | (4 << 23) | (2 << 18) | (3 << 13) | 0),
        ("ADD r5, r4, r24", (1 << 28) | (5 << 23) | (4 << 18) | (24 << 13) | 0),
        ("STORE r31, r0, 60", (5 << 28) | (0 << 23) | (31 << 18) | (0 << 13) | 60),
        ("STORE r7, 8191(r31)", (5 << 28) | (0 << 23) | (31 << 18) | (7 << 13) | 8191),
        ("MUL r2, r0, r24", (7 << 28) | (2 << 23) | (0 << 18) | (24 << 13) | 0),
        ("MAC r5, r2, r4", (8 << 28) | (5 << 23) | (2 << 18) | (4 << 13) | 0),
        ("DIV r2, r0, r24", (9 << 28) | (2 << 23) | (0 << 18) | (24 << 13) | 0),
        ("FADD r0, r3, r24", (10 << 28) | (0 << 23) | (3 << 18) | (24 << 13) | 0),
        ("FMUL r3, r24, r1", (11 << 28) | (3 << 23) | (24 << 18) | (1 << 13) | 0),
        ("BNE r24, r31, 0", (12 << 28) | (0 << 23) | (24 << 18) | (31 << 13) | 0),
        ("BNE r10, r11, -3", (12 << 28) | (0 << 23) | (10 << 18) | (11 << 13) | (0x1FFD)),
    ]
    for asm_line, expected in vectors:
        got = assemble(asm_line)
        assert len(got) == 1 and got[0] == expected, (
            f"Vector failed for '{asm_line}': got 0x{got[0]:08X}, expected 0x{expected:08X}"
        )
        rt = assemble(disassemble_word(got[0]))
        assert rt == got, f"Round-trip failed for '{asm_line}': 0x{got[0]:08X} -> 0x{rt[0]:08X}"

    # 3. Label resolution + comments test
    prog_src = """
    // header comment
    start:
        ADDI r1, r31, 0   ; init counter
        ADDI r2, r31, 4   # limit
    loop:
        ADDI r1, r1, 1
        BNE  r1, r2, loop
        NOP
    """
    words = assemble(prog_src)
    assert len(words) == 5, f"Expected 5 words, got {len(words)}"
    # BNE is at pc=3, loop is at pc=2 -> offset = -1 (0x1FFF)
    op, rd, rs1, rs2, imm = decode_fields(words[3])
    assert (op, rd, rs1, rs2, sext13(imm)) == (OP_BNE, 0, 1, 2, -1)
    assert assemble(disassemble(words)) == words, "Multi-line round-trip mismatch"

    # 4. Sweep all registers r0..r31 on ADD
    for r in range(32):
        w = assemble(f"ADD r{r}, r{(r + 1) & 31}, r{(r + 2) & 31}")[0]
        assert assemble(disassemble_word(w))[0] == w

    print(f"SELF-TEST PASSED: {len(vectors)} bit-exact RTL vectors + labels + r0..r31 sweep OK")
    return 0


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="FMX-DF ISA Assembler / Disassembler")
    parser.add_argument("input", nargs="?", help="Input .s (assemble) or .hex (--disasm) file")
    parser.add_argument("-o", "--output", help="Output file path (default: stdout)")
    parser.add_argument("--disasm", action="store_true", help="Disassemble a .hex file to .s")
    parser.add_argument("--self-test", action="store_true", help="Run built-in RTL encoding self-test")
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_test()

    if not args.input:
        parser.error("input file is required unless --self-test is given")

    with open(args.input, "r", encoding="utf-8") as f:
        content = f.read()

    if args.disasm:
        words = read_hex(content)
        out = disassemble(words)
    else:
        words = assemble(content)
        out = format_hex(words)

    if args.output:
        with open(args.output, "w", encoding="utf-8", newline="\n") as f:
            f.write(out)
    else:
        sys.stdout.write(out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
