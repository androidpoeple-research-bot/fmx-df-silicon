#!/usr/bin/env python3
"""Zero-dependency FMX-DF ISA v2026.12.31-isa1.1 (ISA 1.1.0) Assembler & Disassembler.

Release versioning follows GOV-08 timestamp-first CalVer (`vYYYY.MM.DD-<suffix>`)
with Layer-2 binary SemVer contract (`ISA 1.1.0`).

Matches the 32-bit instruction encoding implemented in rtl/fmx_df_family.v:
  [31:28] op   (4 bits)  - Opcode (OP_NOP=0 .. OP_BITI=15)
  [27:23] rd   (5 bits)  - Destination register (r0..r31) or branch sub-op rd[2:0]
  [22:18] rs1  (5 bits)  - Source register 1 (r0..r31)
  [17:13] rs2  (5 bits)  - Source register 2 (r0..r31)
  [12:0]  imm  (13 bits) - Immediate / shift / sub-op / offset

ISA 1.1.0 expands the 13 base instructions (100% backward-compatible with v1.0)
with 23 new orthogonal instructions (36 total):
  - OP_ALU_EXT (13): SUB, AND, OR, SLL, SRL, SRA, SLT, SLTU, ROR,
                     CZERO.EQZ, CZERO.NEZ, MINU, MAXU (sub-op in imm[3:0])
  - OP_LUI     (14): LUI (loads upper 13 bits {imm[12:0], 19'd0})
  - OP_BITI    (15): ANDI, ORI, XORI, RORI (funct in imm[12:11], imm11 in imm[10:0])
  - OP_BNE     (12): BNE(0), BEQ(1), BLT(2), BGE(3), BLTU(4), BGEU(5) in rd[2:0]

Note: r0 is NOT hardwired to zero in fmx_df_family.v; all r0..r31 are
general-purpose registers initialized to 0 on reset.
"""

from __future__ import annotations

import argparse
import re
import sys
from typing import Dict, List, Optional, Tuple

ISA_RELEASE_VERSION = "v2026.12.31-isa1.1"
ISA_BINARY_SEMVER = "1.1.0"

# Primary 4-bit opcodes (matches rtl/fmx_df_family.v localparams)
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
OP_ALU_EXT = 13
OP_LUI = 14
OP_BITI = 15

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
    "ALU_EXT": OP_ALU_EXT,
    "LUI": OP_LUI,
    "BITI": OP_BITI,
}

OPCODE_NAMES: Dict[int, str] = {v: k for k, v in OPCODE_MAP.items()}

# OP_ALU_EXT (13) sub-opcodes in imm[3:0]
ALU_EXT_FUNCT: Dict[str, int] = {
    "SUB": 0,
    "AND": 1,
    "OR": 2,
    "SLL": 3,
    "SRL": 4,
    "SRA": 5,
    "SLT": 6,
    "SLTU": 7,
    "ROR": 8,
    "CZERO.EQZ": 9,
    "CZERO.NEZ": 10,
    "MINU": 11,
    "MAXU": 12,
}
ALU_EXT_NAMES: Dict[int, str] = {v: k for k, v in ALU_EXT_FUNCT.items()}

# OP_BITI (15) sub-opcodes in imm[12:11]
BITI_FUNCT: Dict[str, int] = {
    "ANDI": 0,
    "ORI": 1,
    "XORI": 2,
    "RORI": 3,
}
BITI_NAMES: Dict[int, str] = {v: k for k, v in BITI_FUNCT.items()}

# OP_BNE (12) 6-way branch sub-opcodes in rd[2:0] (rd=0 stays BNE)
BRANCH_FUNCT: Dict[str, int] = {
    "BNE": 0,
    "BEQ": 1,
    "BLT": 2,
    "BGE": 3,
    "BLTU": 4,
    "BGEU": 5,
}
BRANCH_NAMES: Dict[int, str] = {v: k for k, v in BRANCH_FUNCT.items()}

# Mnemonic aliases for convenience (underscore forms)
MNEMONIC_ALIASES: Dict[str, str] = {
    "CZERO_EQZ": "CZERO.EQZ",
    "CZERO_NEZ": "CZERO.NEZ",
}

R_TYPE_OPS = {"ADD", "XOR", "MUL", "MAC", "DIV", "FADD", "FMUL"}
ALL_MNEMONICS = (
    (set(OPCODE_MAP.keys()) - {"ALU_EXT", "BITI"})
    | set(ALU_EXT_FUNCT.keys())
    | set(BITI_FUNCT.keys())
    | set(BRANCH_FUNCT.keys())
)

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
        mnem = MNEMONIC_ALIASES.get(mnem, mnem)
        ops_text = parts[1] if len(parts) > 1 else ""
        if mnem not in ALL_MNEMONICS:
            raise ValueError(f"Line {line_no}: unknown mnemonic '{parts[0]}'")
        items.append((line_no, mnem, ops_text))
        pc += 1

    words: List[int] = []
    for cur_pc, (line_no, mnem, ops_text) in enumerate(items):
        ops = _split_operands(ops_text)

        if mnem == "NOP":
            if ops:
                raise ValueError(f"Line {line_no}: NOP takes no operands")
            words.append(encode_inst(OP_NOP))

        elif mnem in R_TYPE_OPS:
            if len(ops) != 3:
                raise ValueError(f"Line {line_no}: {mnem} expects 3 operands: rd, rs1, rs2")
            rd = parse_reg(ops[0], line_no)
            rs1 = parse_reg(ops[1], line_no)
            rs2 = parse_reg(ops[2], line_no)
            words.append(encode_inst(OPCODE_MAP[mnem], rd=rd, rs1=rs1, rs2=rs2))

        elif mnem in ALU_EXT_FUNCT:
            if len(ops) != 3:
                raise ValueError(f"Line {line_no}: {mnem} expects 3 operands: rd, rs1, rs2")
            rd = parse_reg(ops[0], line_no)
            rs1 = parse_reg(ops[1], line_no)
            rs2 = parse_reg(ops[2], line_no)
            subop = ALU_EXT_FUNCT[mnem]
            words.append(encode_inst(OP_ALU_EXT, rd=rd, rs1=rs1, rs2=rs2, imm=subop))

        elif mnem == "ROL":
            if len(ops) != 3:
                raise ValueError(f"Line {line_no}: ROL expects 3 operands: rd, rs1, shamt")
            rd = parse_reg(ops[0], line_no)
            rs1 = parse_reg(ops[1], line_no)
            shamt = parse_imm(ops[2], line_no)
            if not (0 <= shamt <= 31):
                raise ValueError(f"Line {line_no}: ROL shift amount out of range 0..31: {shamt}")
            words.append(encode_inst(OP_ROL, rd=rd, rs1=rs1, imm=shamt))

        elif mnem == "ADDI":
            if len(ops) != 3:
                raise ValueError(f"Line {line_no}: ADDI expects 3 operands: rd, rs1, imm")
            rd = parse_reg(ops[0], line_no)
            rs1 = parse_reg(ops[1], line_no)
            imm = parse_imm(ops[2], line_no)
            if not (-4096 <= imm <= 4095):
                raise ValueError(f"Line {line_no}: ADDI immediate out of signed 13-bit range: {imm}")
            words.append(encode_inst(OP_ADDI, rd=rd, rs1=rs1, imm=imm))

        elif mnem == "LUI":
            if len(ops) != 2:
                raise ValueError(f"Line {line_no}: LUI expects 2 operands: rd, imm13")
            rd = parse_reg(ops[0], line_no)
            imm = parse_imm(ops[1], line_no)
            if not (0 <= imm <= 8191):
                raise ValueError(f"Line {line_no}: LUI immediate out of unsigned 13-bit range: {imm}")
            words.append(encode_inst(OP_LUI, rd=rd, imm=imm))

        elif mnem in BITI_FUNCT:
            if len(ops) != 3:
                raise ValueError(f"Line {line_no}: {mnem} expects 3 operands: rd, rs1, imm")
            rd = parse_reg(ops[0], line_no)
            rs1 = parse_reg(ops[1], line_no)
            imm = parse_imm(ops[2], line_no)
            funct = BITI_FUNCT[mnem]
            if mnem == "RORI":
                if not (0 <= imm <= 31):
                    raise ValueError(f"Line {line_no}: RORI shift amount out of range 0..31: {imm}")
            else:
                if not (0 <= imm <= 2047):
                    raise ValueError(f"Line {line_no}: {mnem} immediate out of unsigned 11-bit range 0..2047: {imm}")
            words.append(encode_inst(OP_BITI, rd=rd, rs1=rs1, imm=(funct << 11) | imm))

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
            words.append(encode_inst(OP_LOAD, rd=rd, rs1=rs1, imm=imm))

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
            words.append(encode_inst(OP_STORE, rd=0, rs1=rs1, rs2=rs2, imm=imm))

        elif mnem in BRANCH_FUNCT:
            if len(ops) != 3:
                raise ValueError(f"Line {line_no}: {mnem} expects 3 operands: rs1, rs2, target")
            rs1 = parse_reg(ops[0], line_no)
            rs2 = parse_reg(ops[1], line_no)
            target = ops[2]
            if target in labels:
                off = labels[target] - cur_pc
            else:
                off = parse_imm(target, line_no)
            if not (-4096 <= off <= 4095):
                raise ValueError(f"Line {line_no}: {mnem} offset out of signed 13-bit range: {off}")
            br_funct = BRANCH_FUNCT[mnem]
            words.append(encode_inst(OP_BNE, rd=br_funct, rs1=rs1, rs2=rs2, imm=off))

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
        br_name = BRANCH_NAMES.get(rd & 0x7)
        if br_name is None:
            return f"; UNKNOWN_BR_{rd & 0x7} (0x{word & 0xFFFFFFFF:08X})"
        return f"{br_name} r{rs1}, r{rs2}, {sext13(imm)}"
    if mnem == "ALU_EXT":
        ext_name = ALU_EXT_NAMES.get(imm & 0xF)
        if ext_name is None:
            return f"; UNKNOWN_ALU_EXT_{imm & 0xF} (0x{word & 0xFFFFFFFF:08X})"
        return f"{ext_name} r{rd}, r{rs1}, r{rs2}"
    if mnem == "LUI":
        return f"LUI r{rd}, {imm}"
    if mnem == "BITI":
        funct = (imm >> 11) & 0x3
        bi_name = BITI_NAMES[funct]
        val = (imm & 0x1F) if funct == 3 else (imm & 0x7FF)
        return f"{bi_name} r{rd}, r{rs1}, {val}"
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
    """Bit-for-bit RTL encoding & round-trip self-test for all 36 ISA v1.1 instructions."""
    # 1. Exact opcode IDs matching rtl/fmx_df_family.v localparams
    expected_ops = {
        "NOP": 0, "ADD": 1, "XOR": 2, "ROL": 3, "LOAD": 4, "STORE": 5,
        "ADDI": 6, "MUL": 7, "MAC": 8, "DIV": 9, "FADD": 10, "FMUL": 11,
        "BNE": 12, "ALU_EXT": 13, "LUI": 14, "BITI": 15,
    }
    assert OPCODE_MAP == expected_ops, f"Opcode mismatch: {OPCODE_MAP}"
    assert len(ALL_MNEMONICS) == 36, f"Expected 36 instructions, got {len(ALL_MNEMONICS)}"

    # 2. Match exact bit vectors constructed in rtl/fmx_df_family.v & tb/tb_fmx_family.v
    vectors: List[Tuple[str, int]] = [
        # --- v1.0 base (13 instructions) ---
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
        ("BNE r10, r11, -3", (12 << 28) | (0 << 23) | (10 << 18) | (11 << 13) | 0x1FFD),
        # --- v1.1 OP_ALU_EXT (13 sub-ops) ---
        ("SUB r1, r2, r3", (13 << 28) | (1 << 23) | (2 << 18) | (3 << 13) | 0),
        ("AND r4, r5, r6", (13 << 28) | (4 << 23) | (5 << 18) | (6 << 13) | 1),
        ("OR r7, r8, r9", (13 << 28) | (7 << 23) | (8 << 18) | (9 << 13) | 2),
        ("SLL r10, r11, r12", (13 << 28) | (10 << 23) | (11 << 18) | (12 << 13) | 3),
        ("SRL r13, r14, r15", (13 << 28) | (13 << 23) | (14 << 18) | (15 << 13) | 4),
        ("SRA r16, r17, r18", (13 << 28) | (16 << 23) | (17 << 18) | (18 << 13) | 5),
        ("SLT r19, r20, r21", (13 << 28) | (19 << 23) | (20 << 18) | (21 << 13) | 6),
        ("SLTU r22, r23, r24", (13 << 28) | (22 << 23) | (23 << 18) | (24 << 13) | 7),
        ("ROR r25, r26, r27", (13 << 28) | (25 << 23) | (26 << 18) | (27 << 13) | 8),
        ("CZERO.EQZ r28, r29, r30", (13 << 28) | (28 << 23) | (29 << 18) | (30 << 13) | 9),
        ("CZERO.NEZ r29, r30, r31", (13 << 28) | (29 << 23) | (30 << 18) | (31 << 13) | 10),
        ("MINU r30, r0, r1", (13 << 28) | (30 << 23) | (0 << 18) | (1 << 13) | 11),
        ("MAXU r31, r2, r3", (13 << 28) | (31 << 23) | (2 << 18) | (3 << 13) | 12),
        # --- v1.1 OP_LUI (1 instruction) ---
        ("LUI r5, 0x1A5B", (14 << 28) | (5 << 23) | (0 << 18) | (0 << 13) | 0x1A5B),
        ("LUI r0, 0", (14 << 28) | (0 << 23) | 0),
        ("LUI r31, 8191", (14 << 28) | (31 << 23) | 0x1FFF),
        # --- v1.1 OP_BITI (4 instructions) ---
        ("ANDI r1, r2, 0x7FF", (15 << 28) | (1 << 23) | (2 << 18) | (0 << 11) | 0x7FF),
        ("ORI r3, r4, 0x155", (15 << 28) | (3 << 23) | (4 << 18) | (1 << 11) | 0x155),
        ("XORI r5, r6, 0x3AA", (15 << 28) | (5 << 23) | (6 << 18) | (2 << 11) | 0x3AA),
        ("RORI r7, r8, 13", (15 << 28) | (7 << 23) | (8 << 18) | (3 << 11) | 13),
        ("RORI r9, r10, 31", (15 << 28) | (9 << 23) | (10 << 18) | (3 << 11) | 31),
        # --- v1.1 6-way branches on OP_BNE (5 new + BNE above) ---
        ("BEQ r1, r2, 5", (12 << 28) | (1 << 23) | (1 << 18) | (2 << 13) | 5),
        ("BLT r3, r4, -2", (12 << 28) | (2 << 23) | (3 << 18) | (4 << 13) | 0x1FFE),
        ("BGE r5, r6, 12", (12 << 28) | (3 << 23) | (5 << 18) | (6 << 13) | 12),
        ("BLTU r7, r8, -4096", (12 << 28) | (4 << 23) | (7 << 18) | (8 << 13) | 0x1000),
        ("BGEU r9, r10, 4095", (12 << 28) | (5 << 23) | (9 << 18) | (10 << 13) | 0x0FFF),
    ]
    for asm_line, expected in vectors:
        got = assemble(asm_line)
        assert len(got) == 1 and got[0] == expected, (
            f"Vector failed for '{asm_line}': got 0x{got[0]:08X}, expected 0x{expected:08X}"
        )
        rt = assemble(disassemble_word(got[0]))
        assert rt == got, f"Round-trip failed for '{asm_line}': 0x{got[0]:08X} -> 0x{rt[0]:08X}"

    # 3. Alias test for CZERO_EQZ / CZERO_NEZ
    assert assemble("CZERO_EQZ r1, r2, r3") == assemble("CZERO.EQZ r1, r2, r3")
    assert assemble("CZERO_NEZ r1, r2, r3") == assemble("CZERO.NEZ r1, r2, r3")

    # 4. Label resolution + comments test (including new branch ops)
    prog_src = """
    // header comment
    start:
        ADDI r1, r31, 0   ; init counter
        ADDI r2, r31, 4   # limit
    loop:
        ADDI r1, r1, 1
        BLT  r1, r2, loop
        BEQ  r1, r2, done
        NOP
    done:
        NOP
    """
    words = assemble(prog_src)
    assert len(words) == 7, f"Expected 7 words, got {len(words)}"
    # BLT is at pc=3, loop is at pc=2 -> offset = -1 (0x1FFF), rd=2
    op, rd, rs1, rs2, imm = decode_fields(words[3])
    assert (op, rd, rs1, rs2, sext13(imm)) == (OP_BNE, 2, 1, 2, -1)
    # BEQ is at pc=4, done is at pc=6 -> offset = +2, rd=1
    op, rd, rs1, rs2, imm = decode_fields(words[4])
    assert (op, rd, rs1, rs2, sext13(imm)) == (OP_BNE, 1, 1, 2, 2)
    assert assemble(disassemble(words)) == words, "Multi-line round-trip mismatch"

    # 5. Sweep all registers r0..r31 on ADD and SUB
    for r in range(32):
        for mnem in ("ADD", "SUB"):
            w = assemble(f"{mnem} r{r}, r{(r + 1) & 31}, r{(r + 2) & 31}")[0]
            assert assemble(disassemble_word(w))[0] == w

    print(
        f"SELF-TEST PASSED [{ISA_RELEASE_VERSION} / ISA {ISA_BINARY_SEMVER}]: "
        f"{len(ALL_MNEMONICS)} instructions, "
        f"{len(vectors)} bit-exact RTL vectors + aliases + labels + r0..r31 sweep OK"
    )
    return 0


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description=f"FMX-DF ISA {ISA_RELEASE_VERSION} (ISA {ISA_BINARY_SEMVER}) Assembler / Disassembler"
    )
    parser.add_argument("input", nargs="?", help="Input .s (assemble) or .hex (--disasm) file")
    parser.add_argument("-o", "--output", help="Output file path (default: stdout)")
    parser.add_argument(
        "--version",
        action="version",
        version=f"fmx_asm {ISA_RELEASE_VERSION} (ISA {ISA_BINARY_SEMVER})",
    )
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
