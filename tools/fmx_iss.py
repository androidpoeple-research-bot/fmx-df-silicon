#!/usr/bin/env python3
"""Zero-dependency Golden ISS for FMX-DF v2026.12.31-isa1.1 (ISA 1.1.0, 36 instructions).

Matches rtl/fmx_df_family.v bit-for-bit:
  - [31:28] op   (4 bits)
  - [27:23] rd   (5 bits) or branch sub-op rd[2:0]
  - [22:18] rs1  (5 bits)
  - [17:13] rs2  (5 bits)
  - [12:0]  imm  (13 bits)

Verified RTL semantics notes:
  - r0 is NOT hardwired to zero in rtl/fmx_df_family.v (all r0..r31 are GPRs
    initialized to 0 on reset; pass r0_hardwired=True for strict-r0 mode).
  - OP_DIV performs unsigned 32-bit division; when rs2 == 0, RTL forces
    divisor = 1 so result is rs1 (no trap, no 0xFFFFFFFF).
  - OP_LOAD / OP_STORE compute 16-bit word address = (rf[rs1][15:0] + imm[12:0])
    with zero-extended 13-bit offset. Accesses with addr >= arena_limit latch
    trap_oob = 1 and halt further architectural commits.
  - OP_NOP is NOT counted in retired_cnt (matches ret_s4_0/ret_s4_1 in RTL).
"""

from __future__ import annotations

import argparse
import random
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

# Primary 4-bit opcodes (matches rtl/fmx_df_family.v)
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

# 6-way branch sub-opcodes in rd[2:0] of OP_BNE
BR_BNE = 0
BR_BEQ = 1
BR_BLT = 2
BR_BGE = 3
BR_BLTU = 4
BR_BGEU = 5

# OP_ALU_EXT (13) sub-opcodes in imm[3:0]
EXT_SUB = 0
EXT_AND = 1
EXT_OR = 2
EXT_SLL = 3
EXT_SRL = 4
EXT_SRA = 5
EXT_SLT = 6
EXT_SLTU = 7
EXT_ROR = 8
EXT_CZERO_EQZ = 9
EXT_CZERO_NEZ = 10
EXT_MINU = 11
EXT_MAXU = 12

# OP_BITI (15) sub-opcodes in imm[12:11]
BITI_ANDI = 0
BITI_ORI = 1
BITI_XORI = 2
BITI_RORI = 3

MASK32 = 0xFFFFFFFF
FNV_INIT = 0x811C9DC5
FNV_PRIME = 0x01000193


def u32(x: int) -> int:
    return x & MASK32


def s32(x: int) -> int:
    v = x & MASK32
    return v - 0x100000000 if (v & 0x80000000) else v


def sext13(imm: int) -> int:
    v = imm & 0x1FFF
    return v - 0x2000 if (v & 0x1000) else v


def rol32(a: int, sh: int) -> int:
    a = u32(a)
    s = sh & 0x1F
    if s == 0:
        return a
    return u32((a << s) | (a >> (32 - s)))


def ror32(a: int, sh: int) -> int:
    a = u32(a)
    s = sh & 0x1F
    if s == 0:
        return a
    return u32((a >> s) | (a << (32 - s)))


def encode_inst(op: int, rd: int = 0, rs1: int = 0, rs2: int = 0, imm: int = 0) -> int:
    return (
        ((op & 0xF) << 28)
        | ((rd & 0x1F) << 23)
        | ((rs1 & 0x1F) << 18)
        | ((rs2 & 0x1F) << 13)
        | (imm & 0x1FFF)
    )


def decode_fields(word: int) -> Tuple[int, int, int, int, int]:
    w = u32(word)
    return (
        (w >> 28) & 0xF,
        (w >> 23) & 0x1F,
        (w >> 18) & 0x1F,
        (w >> 13) & 0x1F,
        w & 0x1FFF,
    )


def alu32(op: int, a: int, b: int, imm: int) -> int:
    """Bit-exact match of alu32() in rtl/fmx_df_family.v."""
    a = u32(a)
    b = u32(b)
    sh = imm & 0x1F
    bsh = b & 0x1F
    if op == OP_ADD:
        return u32(a + b)
    if op == OP_XOR:
        return u32(a ^ b)
    if op == OP_ROL:
        return rol32(a, sh)
    if op == OP_ADDI:
        return u32(a + sext13(imm))
    if op == OP_ALU_EXT:
        sub = imm & 0xF
        if sub == EXT_SUB:
            return u32(a - b)
        if sub == EXT_AND:
            return u32(a & b)
        if sub == EXT_OR:
            return u32(a | b)
        if sub == EXT_SLL:
            return u32(a << bsh)
        if sub == EXT_SRL:
            return u32(a >> bsh)
        if sub == EXT_SRA:
            return u32(s32(a) >> bsh)
        if sub == EXT_SLT:
            return 1 if s32(a) < s32(b) else 0
        if sub == EXT_SLTU:
            return 1 if a < b else 0
        if sub == EXT_ROR:
            return ror32(a, bsh)
        if sub == EXT_CZERO_EQZ:
            return 0 if b == 0 else a
        if sub == EXT_CZERO_NEZ:
            return 0 if b != 0 else a
        if sub == EXT_MINU:
            return a if a < b else b
        if sub == EXT_MAXU:
            return a if a > b else b
        return 0
    if op == OP_LUI:
        return u32((imm & 0x1FFF) << 19)
    if op == OP_BITI:
        funct = (imm >> 11) & 0x3
        if funct == BITI_ANDI:
            return u32(a & (imm & 0x7FF))
        if funct == BITI_ORI:
            return u32(a | (imm & 0x7FF))
        if funct == BITI_XORI:
            return u32(a ^ (imm & 0x7FF))
        if funct == BITI_RORI:
            return ror32(a, sh)
        return a
    return a


def mul32(a: int, b: int) -> int:
    """Bit-exact match of 4-cycle split-partial-product MUL in RTL."""
    return u32(u32(a) * u32(b))


def div32_rtl(a: int, b: int) -> int:
    """Bit-exact match of 32-cycle non-blocking radix-2 DIV in RTL."""
    a = u32(a)
    b = u32(b)
    divisor = 1 if b == 0 else b
    return u32(a // divisor)


def fadd32_rtl(a: int, b: int) -> int:
    """Bit-exact match of OP_FADD in rtl/fmx_df_family.v."""
    a = u32(a)
    b = u32(b)
    sa = (a >> 31) & 1
    ea = (a >> 23) & 0xFF
    ma = (a & 0x7FFFFF) if ea == 0 else ((1 << 23) | (a & 0x7FFFFF))
    sb = (b >> 31) & 1
    eb = (b >> 23) & 0xFF
    mb = (b & 0x7FFFFF) if eb == 0 else ((1 << 23) | (b & 0x7FFFFF))

    agtb = (ea > eb) or ((ea == eb) and (ma >= mb))
    emax = ea if agtb else eb
    ediff = (ea - eb) if agtb else (eb - ea)
    mbig = ma if agtb else mb
    msml = mb if agtb else ma
    maln = 0 if ediff >= 24 else (msml >> ediff)
    res_sign = sa if agtb else sb
    res_mant = (mbig + maln) if sa == sb else (mbig - maln)
    res_mant &= 0x1FFFFFF  # 25-bit

    if res_mant == 0:
        return 0
    if res_mant & (1 << 24):
        exp = (emax + 1) & 0xFF
        frac = (res_mant >> 1) & 0x7FFFFF
        return u32((res_sign << 31) | (exp << 23) | frac)
    if res_mant & (1 << 23):
        exp = emax & 0xFF
        frac = res_mant & 0x7FFFFF
        return u32((res_sign << 31) | (exp << 23) | frac)
    exp = (emax - 1) & 0xFF
    frac = ((res_mant & 0x3FFFFF) << 1) & 0x7FFFFF
    return u32((res_sign << 31) | (exp << 23) | frac)


def fmul32_rtl(a: int, b: int) -> int:
    """Bit-exact match of OP_FMUL in rtl/fmx_df_family.v."""
    a = u32(a)
    b = u32(b)
    sa = (a >> 31) & 1
    ea = (a >> 23) & 0xFF
    ma = (a & 0x7FFFFF) if ea == 0 else ((1 << 23) | (a & 0x7FFFFF))
    sb = (b >> 31) & 1
    eb = (b >> 23) & 0xFF
    mb = (b & 0x7FFFFF) if eb == 0 else ((1 << 23) | (b & 0x7FFFFF))

    sign = sa ^ sb
    exp9 = (ea + eb - 127) & 0x1FF
    prod = (ma * mb) & ((1 << 48) - 1)

    if prod == 0:
        return 0
    if prod & (1 << 47):
        exp = (exp9 + 1) & 0xFF
        frac = (prod >> 24) & 0x7FFFFF
        return u32((sign << 31) | (exp << 23) | frac)
    exp = exp9 & 0xFF
    frac = (prod >> 23) & 0x7FFFFF
    return u32((sign << 31) | (exp << 23) | frac)


def eval_branch(br_sub: int, a: int, b: int) -> bool:
    """Bit-exact match of br_actual_taken in rtl/fmx_df_family.v."""
    a = u32(a)
    b = u32(b)
    sub = br_sub & 0x7
    if sub == BR_BNE:
        return a != b
    if sub == BR_BEQ:
        return a == b
    if sub == BR_BLT:
        return s32(a) < s32(b)
    if sub == BR_BGE:
        return s32(a) >= s32(b)
    if sub == BR_BLTU:
        return a < b
    if sub == BR_BGEU:
        return a >= b
    return a != b


def store_checksum_update(checksum: int, addr: int, wdata: int) -> int:
    c = u32(checksum)
    c = u32((c ^ (addr & 0xFFFF)) * FNV_PRIME)
    c = u32((c ^ u32(wdata)) * FNV_PRIME)
    return c


@dataclass
class FmxIss:
    arena_limit: int = 4096
    r0_hardwired: bool = False  # False matches rtl/fmx_df_family.v bit-for-bit
    rf: List[int] = field(default_factory=lambda: [0] * 32)
    pc: int = 0
    trap_oob: bool = False
    retired_cnt: int = 0
    branch_taken_cnt: int = 0
    mem: Dict[int, int] = field(default_factory=dict)
    store_log: List[Tuple[int, int]] = field(default_factory=list)
    store_checksum: int = FNV_INIT

    def reset(self) -> None:
        self.rf = [0] * 32
        self.pc = 0
        self.trap_oob = False
        self.retired_cnt = 0
        self.branch_taken_cnt = 0
        self.mem.clear()
        self.store_log.clear()
        self.store_checksum = FNV_INIT

    def _read_reg(self, idx: int) -> int:
        if self.r0_hardwired and idx == 0:
            return 0
        return u32(self.rf[idx])

    def _write_reg(self, idx: int, val: int) -> None:
        if self.r0_hardwired and idx == 0:
            return
        self.rf[idx] = u32(val)

    def step(self, word: int, linear_mode: bool = False) -> bool:
        """Execute one 32-bit instruction word. Returns False if halted by trap_oob."""
        if self.trap_oob:
            return False

        op, rd, rs1, rs2, imm = decode_fields(word)
        a = self._read_reg(rs1)
        b = self._read_reg(rs2)
        next_pc = self.pc + 1

        if op == OP_NOP:
            pass
        elif op in (OP_ADD, OP_XOR, OP_ROL, OP_ADDI, OP_ALU_EXT, OP_LUI, OP_BITI):
            self._write_reg(rd, alu32(op, a, b, imm))
            self.retired_cnt += 1
        elif op == OP_LOAD:
            addr = (a + (imm & 0x1FFF)) & 0xFFFF
            if addr >= self.arena_limit:
                self.trap_oob = True
                return False
            self._write_reg(rd, self.mem.get(addr, 0))
            self.retired_cnt += 1
        elif op == OP_STORE:
            addr = (a + (imm & 0x1FFF)) & 0xFFFF
            if addr >= self.arena_limit:
                self.trap_oob = True
                return False
            self.mem[addr] = b
            self.store_log.append((addr, b))
            self.store_checksum = store_checksum_update(self.store_checksum, addr, b)
            self.retired_cnt += 1
        elif op == OP_MUL:
            self._write_reg(rd, mul32(a, b))
            self.retired_cnt += 1
        elif op == OP_MAC:
            acc = self._read_reg(rd)
            self._write_reg(rd, u32(mul32(a, b) + acc))
            self.retired_cnt += 1
        elif op == OP_DIV:
            self._write_reg(rd, div32_rtl(a, b))
            self.retired_cnt += 1
        elif op == OP_FADD:
            self._write_reg(rd, fadd32_rtl(a, b))
            self.retired_cnt += 1
        elif op == OP_FMUL:
            self._write_reg(rd, fmul32_rtl(a, b))
            self.retired_cnt += 1
        elif op == OP_BNE:
            taken = eval_branch(rd, a, b)
            if taken:
                self.branch_taken_cnt += 1
                if not linear_mode:
                    next_pc = self.pc + sext13(imm)
            self.retired_cnt += 1

        self.pc = next_pc
        return True

    def run(
        self,
        program: List[int],
        max_steps: int = 100000,
        linear_mode: bool = False,
    ) -> int:
        steps = 0
        while not self.trap_oob and steps < max_steps:
            if not (0 <= self.pc < len(program)):
                break
            if not self.step(program[self.pc], linear_mode=linear_mode):
                break
            steps += 1
        return steps


def read_hex(text: str) -> List[int]:
    words: List[int] = []
    for raw in text.splitlines():
        line = raw.split("//")[0].split("#")[0].split(";")[0].strip()
        if not line or line.startswith("@"):
            continue
        words.append(int(line, 16) & MASK32)
    return words


def format_hex(words: List[int]) -> str:
    return "\n".join(f"{u32(w):08X}" for w in words) + ("\n" if words else "")


def gen_random_program(
    seed: int,
    count: int,
    arena_limit: int = 256,
    allow_oob: bool = False,
    include_dsp_fpu: bool = True,
    include_branches: bool = True,
    safe_base_reg: int = 31,
) -> List[int]:
    """Deterministic seeded random instruction generator covering all 36 ISA v1.1 instructions."""
    rng = random.Random(seed)
    words: List[int] = []
    # Keep safe_base_reg at 0 when not allowing OOB so base+imm stays bounded
    reg_pool = [r for r in range(32) if allow_oob or r != safe_base_reg]

    def rand_rd() -> int:
        return rng.choice(reg_pool)

    def rand_rs() -> int:
        return rng.randrange(32)

    all_kinds = [
        "NOP", "ADD", "XOR", "ROL", "LOAD", "STORE", "ADDI", "LUI",
        "SUB", "AND", "OR", "SLL", "SRL", "SRA", "SLT", "SLTU",
        "ROR", "CZERO.EQZ", "CZERO.NEZ", "MINU", "MAXU",
        "ANDI", "ORI", "XORI", "RORI",
    ]
    if include_dsp_fpu:
        all_kinds.extend(["MUL", "MAC", "DIV", "FADD", "FMUL"])
    if include_branches:
        all_kinds.extend(["BNE", "BEQ", "BLT", "BGE", "BLTU", "BGEU"])

    for i in range(count):
        kind = rng.choice(all_kinds) if i >= len(all_kinds) else all_kinds[i]
        if kind == "NOP":
            words.append(encode_inst(OP_NOP))
        elif kind == "ADD":
            words.append(encode_inst(OP_ADD, rand_rd(), rand_rs(), rand_rs()))
        elif kind == "XOR":
            words.append(encode_inst(OP_XOR, rand_rd(), rand_rs(), rand_rs()))
        elif kind == "ROL":
            words.append(encode_inst(OP_ROL, rand_rd(), rand_rs(), 0, rng.randrange(32)))
        elif kind == "LOAD":
            if allow_oob:
                rs1 = rand_rs()
                imm = rng.randint(0, max(1, arena_limit + 64))
            else:
                rs1 = safe_base_reg
                imm = rng.randrange(max(1, arena_limit))
            words.append(encode_inst(OP_LOAD, rand_rd(), rs1, 0, imm & 0x1FFF))
        elif kind == "STORE":
            if allow_oob:
                rs1 = rand_rs()
                imm = rng.randint(0, max(1, arena_limit + 64))
            else:
                rs1 = safe_base_reg
                imm = rng.randrange(max(1, arena_limit))
            words.append(encode_inst(OP_STORE, 0, rs1, rand_rs(), imm & 0x1FFF))
        elif kind == "ADDI":
            words.append(encode_inst(OP_ADDI, rand_rd(), rand_rs(), 0, rng.randint(-4096, 4095)))
        elif kind == "MUL":
            words.append(encode_inst(OP_MUL, rand_rd(), rand_rs(), rand_rs()))
        elif kind == "MAC":
            words.append(encode_inst(OP_MAC, rand_rd(), rand_rs(), rand_rs()))
        elif kind == "DIV":
            words.append(encode_inst(OP_DIV, rand_rd(), rand_rs(), rand_rs()))
        elif kind == "FADD":
            words.append(encode_inst(OP_FADD, rand_rd(), rand_rs(), rand_rs()))
        elif kind == "FMUL":
            words.append(encode_inst(OP_FMUL, rand_rd(), rand_rs(), rand_rs()))
        elif kind == "LUI":
            words.append(encode_inst(OP_LUI, rand_rd(), 0, 0, rng.randrange(8192)))
        elif kind == "SUB":
            words.append(encode_inst(OP_ALU_EXT, rand_rd(), rand_rs(), rand_rs(), EXT_SUB))
        elif kind == "AND":
            words.append(encode_inst(OP_ALU_EXT, rand_rd(), rand_rs(), rand_rs(), EXT_AND))
        elif kind == "OR":
            words.append(encode_inst(OP_ALU_EXT, rand_rd(), rand_rs(), rand_rs(), EXT_OR))
        elif kind == "SLL":
            words.append(encode_inst(OP_ALU_EXT, rand_rd(), rand_rs(), rand_rs(), EXT_SLL))
        elif kind == "SRL":
            words.append(encode_inst(OP_ALU_EXT, rand_rd(), rand_rs(), rand_rs(), EXT_SRL))
        elif kind == "SRA":
            words.append(encode_inst(OP_ALU_EXT, rand_rd(), rand_rs(), rand_rs(), EXT_SRA))
        elif kind == "SLT":
            words.append(encode_inst(OP_ALU_EXT, rand_rd(), rand_rs(), rand_rs(), EXT_SLT))
        elif kind == "SLTU":
            words.append(encode_inst(OP_ALU_EXT, rand_rd(), rand_rs(), rand_rs(), EXT_SLTU))
        elif kind == "ROR":
            words.append(encode_inst(OP_ALU_EXT, rand_rd(), rand_rs(), rand_rs(), EXT_ROR))
        elif kind == "CZERO.EQZ":
            words.append(encode_inst(OP_ALU_EXT, rand_rd(), rand_rs(), rand_rs(), EXT_CZERO_EQZ))
        elif kind == "CZERO.NEZ":
            words.append(encode_inst(OP_ALU_EXT, rand_rd(), rand_rs(), rand_rs(), EXT_CZERO_NEZ))
        elif kind == "MINU":
            words.append(encode_inst(OP_ALU_EXT, rand_rd(), rand_rs(), rand_rs(), EXT_MINU))
        elif kind == "MAXU":
            words.append(encode_inst(OP_ALU_EXT, rand_rd(), rand_rs(), rand_rs(), EXT_MAXU))
        elif kind == "ANDI":
            words.append(encode_inst(OP_BITI, rand_rd(), rand_rs(), 0, (BITI_ANDI << 11) | rng.randrange(2048)))
        elif kind == "ORI":
            words.append(encode_inst(OP_BITI, rand_rd(), rand_rs(), 0, (BITI_ORI << 11) | rng.randrange(2048)))
        elif kind == "XORI":
            words.append(encode_inst(OP_BITI, rand_rd(), rand_rs(), 0, (BITI_XORI << 11) | rng.randrange(2048)))
        elif kind == "RORI":
            words.append(encode_inst(OP_BITI, rand_rd(), rand_rs(), 0, (BITI_RORI << 11) | rng.randrange(32)))
        elif kind == "BNE":
            words.append(encode_inst(OP_BNE, BR_BNE, rand_rs(), rand_rs(), 1))
        elif kind == "BEQ":
            words.append(encode_inst(OP_BNE, BR_BEQ, rand_rs(), rand_rs(), 1))
        elif kind == "BLT":
            words.append(encode_inst(OP_BNE, BR_BLT, rand_rs(), rand_rs(), 1))
        elif kind == "BGE":
            words.append(encode_inst(OP_BNE, BR_BGE, rand_rs(), rand_rs(), 1))
        elif kind == "BLTU":
            words.append(encode_inst(OP_BNE, BR_BLTU, rand_rs(), rand_rs(), 1))
        elif kind == "BGEU":
            words.append(encode_inst(OP_BNE, BR_BGEU, rand_rs(), rand_rs(), 1))
    return words


def emit_difftest_hex(iss: FmxIss, program: List[int], path: str) -> None:
    lines = [
        f"// FMX-DF Difftest Hex Vector (ISA 1.1.0)",
        f"// GOLDEN_RETIRED={iss.retired_cnt}",
        f"// GOLDEN_TRAP_OOB={1 if iss.trap_oob else 0}",
        f"// GOLDEN_ST_COUNT={len(iss.store_log)}",
        f"// GOLDEN_ST_CHECKSUM=0x{iss.store_checksum:08X}",
        f"// GOLDEN_BR_TAKEN={iss.branch_taken_cnt}",
    ]
    for w in program:
        lines.append(f"{u32(w):08X}")
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")


def run_self_test() -> int:
    # 1. All 36 instructions directed verification (matches tb/tb_fmx_isa_v11.v + RTL)
    iss = FmxIss(arena_limit=128, r0_hardwired=False)
    prog = [
        encode_inst(OP_NOP),                                        # NOP (not retired)
        encode_inst(OP_ADDI, 1, 31, 0, 20),                         # r1 = 20
        encode_inst(OP_ADDI, 2, 31, 0, 6),                          # r2 = 6
        encode_inst(OP_ADDI, 3, 31, 0, -8),                         # r3 = 0xFFFFFFF8
        encode_inst(OP_LUI, 5, 0, 0, 0x1A5B),                       # r5 = 0xD2D80000
        encode_inst(OP_ADD, 6, 1, 2, 0),                            # r6 = 26
        encode_inst(OP_XOR, 7, 1, 2, 0),                            # r7 = 18
        encode_inst(OP_ROL, 8, 1, 0, 4),                            # r8 = 320
        encode_inst(OP_ROL, 9, 1, 0, 0),                            # r9 = 20 (sh=0)
        encode_inst(OP_ALU_EXT, 10, 1, 2, EXT_SUB),                 # r10 = 14
        encode_inst(OP_ALU_EXT, 11, 1, 2, EXT_AND),                 # r11 = 4
        encode_inst(OP_ALU_EXT, 12, 1, 2, EXT_OR),                  # r12 = 22
        encode_inst(OP_ALU_EXT, 13, 1, 2, EXT_SLL),                 # r13 = 1280
        encode_inst(OP_ALU_EXT, 14, 3, 2, EXT_SRL),                 # r14 = 0x03FFFFFF
        encode_inst(OP_ALU_EXT, 15, 3, 2, EXT_SRA),                 # r15 = 0xFFFFFFFF
        encode_inst(OP_ALU_EXT, 16, 3, 2, EXT_SLT),                 # r16 = 1
        encode_inst(OP_ALU_EXT, 17, 3, 2, EXT_SLTU),                # r17 = 0
        encode_inst(OP_ALU_EXT, 18, 1, 2, EXT_ROR),                 # r18 = 0x50000000
        encode_inst(OP_ALU_EXT, 19, 1, 4, EXT_CZERO_EQZ),           # r19 = 0
        encode_inst(OP_ALU_EXT, 20, 1, 2, EXT_CZERO_EQZ),           # r20 = 20
        encode_inst(OP_ALU_EXT, 21, 1, 4, EXT_CZERO_NEZ),           # r21 = 20
        encode_inst(OP_ALU_EXT, 22, 1, 2, EXT_CZERO_NEZ),           # r22 = 0
        encode_inst(OP_ALU_EXT, 23, 1, 2, EXT_MINU),                # r23 = 6
        encode_inst(OP_ALU_EXT, 24, 3, 1, EXT_MAXU),                # r24 = 0xFFFFFFF8
        encode_inst(OP_BITI, 25, 1, 0, (BITI_ANDI << 11) | 0x00F),  # r25 = 4
        encode_inst(OP_BITI, 26, 1, 0, (BITI_ORI << 11) | 0x101),   # r26 = 0x115
        encode_inst(OP_BITI, 27, 1, 0, (BITI_XORI << 11) | 0x03F),  # r27 = 0x02B
        encode_inst(OP_BITI, 28, 1, 0, (BITI_RORI << 11) | 2),      # r28 = 5
        encode_inst(OP_MUL, 29, 1, 2, 0),                           # r29 = 120
        encode_inst(OP_MAC, 29, 1, 2, 0),                           # r29 = 240
        encode_inst(OP_DIV, 30, 1, 2, 0),                           # r30 = 3
        encode_inst(OP_STORE, 0, 31, 29, 10),                       # mem[10] = 240
        encode_inst(OP_LOAD, 0, 31, 0, 10),                         # r0 = 240 (writable in RTL!)
    ]
    iss.run(prog, linear_mode=True)
    assert not iss.trap_oob
    assert iss.retired_cnt == len(prog) - 1  # NOP not counted
    assert iss.rf[1] == 20 and iss.rf[2] == 6 and iss.rf[3] == 0xFFFFFFF8
    assert iss.rf[5] == 0xD2D80000
    assert iss.rf[6] == 26 and iss.rf[7] == 18 and iss.rf[8] == 320 and iss.rf[9] == 20
    assert iss.rf[10] == 14 and iss.rf[11] == 4 and iss.rf[12] == 22 and iss.rf[13] == 1280
    assert iss.rf[14] == 0x03FFFFFF and iss.rf[15] == 0xFFFFFFFF
    assert iss.rf[16] == 1 and iss.rf[17] == 0 and iss.rf[18] == 0x50000000
    assert iss.rf[19] == 0 and iss.rf[20] == 20 and iss.rf[21] == 20 and iss.rf[22] == 0
    assert iss.rf[23] == 6 and iss.rf[24] == 0xFFFFFFF8
    assert iss.rf[25] == 4 and iss.rf[26] == 0x115 and iss.rf[27] == 0x02B and iss.rf[28] == 5
    assert iss.rf[29] == 240 and iss.rf[30] == 3 and iss.rf[0] == 240
    assert iss.store_log == [(10, 240)]

    # 2. DIV by zero (RTL sets divisor=1 -> returns dividend)
    iss_div = FmxIss()
    iss_div.rf[1] = 0x12345678
    iss_div.rf[2] = 0
    iss_div.step(encode_inst(OP_DIV, 3, 1, 2, 0))
    assert iss_div.rf[3] == 0x12345678 and not iss_div.trap_oob

    # 3. r0 immutability mode check (optional strict mode)
    iss_r0 = FmxIss(r0_hardwired=True)
    iss_r0.step(encode_inst(OP_ADDI, 0, 31, 0, 42))
    assert iss_r0.rf[0] == 0

    # 4. arena_limit OOB trap latching for both LOAD and STORE
    iss_ld_oob = FmxIss(arena_limit=16)
    iss_ld_oob.step(encode_inst(OP_LOAD, 1, 31, 0, 16))
    assert iss_ld_oob.trap_oob and iss_ld_oob.retired_cnt == 0
    assert not iss_ld_oob.step(encode_inst(OP_ADDI, 2, 31, 0, 99))
    assert iss_ld_oob.rf[2] == 0

    iss_st_oob = FmxIss(arena_limit=16)
    iss_st_oob.step(encode_inst(OP_STORE, 0, 31, 1, 16))
    assert iss_st_oob.trap_oob and iss_st_oob.retired_cnt == 0 and len(iss_st_oob.store_log) == 0

    # 5. 6-way branches
    assert eval_branch(BR_BNE, 20, 6) is True
    assert eval_branch(BR_BEQ, 20, 20) is True
    assert eval_branch(BR_BLT, 0xFFFFFFF8, 6) is True
    assert eval_branch(BR_BGE, 20, 0xFFFFFFF8) is True
    assert eval_branch(BR_BLTU, 6, 0xFFFFFFF8) is True
    assert eval_branch(BR_BGEU, 0xFFFFFFF8, 20) is True
    assert eval_branch(BR_BLT, 6, 0xFFFFFFF8) is False

    # 6. FP32 FADD & FMUL (1.5 + 2.5 = 4.0, 1.5 * 2.0 = 3.0)
    assert fadd32_rtl(0x3FC00000, 0x40200000) == 0x40800000
    assert fmul32_rtl(0x3FC00000, 0x40000000) == 0x40400000
    assert fadd32_rtl(0x00000000, 0x3F800000) == 0x3F800000
    assert fmul32_rtl(0x00000000, 0x40400000) == 0x00000000

    # 7. 5 seeded random programs (1000+ instructions total)
    total_insts = 0
    for seed in (1, 42, 1337, 2026, 99999):
        rprog = gen_random_program(seed=seed, count=220, arena_limit=256, allow_oob=False)
        iss_r = FmxIss(arena_limit=256)
        iss_r.run(rprog, linear_mode=True)
        assert not iss_r.trap_oob, f"Unexpected OOB trap on safe seed={seed}"
        assert iss_r.retired_cnt > 0
        # Determinism check
        iss_r2 = FmxIss(arena_limit=256)
        iss_r2.run(rprog, linear_mode=True)
        assert iss_r.rf == iss_r2.rf
        assert iss_r.store_checksum == iss_r2.store_checksum
        assert iss_r.retired_cnt == iss_r2.retired_cnt
        total_insts += len(rprog)

    assert total_insts >= 1000
    print(
        f"SELF-TEST PASSED: 36/36 ISA v1.1 ops, r0 RTL+strict modes, DIV-by-0, "
        f"OOB trap latching, 6-way branches, FP32 FADD/FMUL, "
        f"5 seeded random programs ({total_insts} insts total) OK"
    )
    return 0


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="FMX-DF v2026.12.31-isa1.1 Golden ISS")
    parser.add_argument("input", nargs="?", help="Input .hex instruction file")
    parser.add_argument("--arena-limit", type=int, default=4096, help="Arena word limit (default: 4096)")
    parser.add_argument("--r0-hardwired", action="store_true", help="Treat r0 as hardwired zero (RTL default: False)")
    parser.add_argument("--linear", action="store_true", help="Execute branches linearly without jumping PC")
    parser.add_argument("--gen-rand", action="store_true", help="Generate seeded random instruction stream")
    parser.add_argument("--seed", type=int, default=42, help="PRNG seed for --gen-rand")
    parser.add_argument("--count", type=int, default=64, help="Instruction count for --gen-rand")
    parser.add_argument("--oob", action="store_true", help="Allow OOB memory addresses in --gen-rand")
    parser.add_argument("--no-dsp-fpu", action="store_true", help="Omit MUL/MAC/DIV/FADD/FMUL (Nano tier)")
    parser.add_argument("--no-branch", action="store_true", help="Omit OP_BNE branches")
    parser.add_argument("-o", "--output", help="Output path for --gen-rand")
    parser.add_argument("--emit-difftest-hex", help="Emit .hex file with golden comment headers")
    parser.add_argument("--self-test", action="store_true", help="Run built-in verification suite")
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_test()

    if args.gen_rand:
        words = gen_random_program(
            seed=args.seed,
            count=args.count,
            arena_limit=args.arena_limit,
            allow_oob=args.oob,
            include_dsp_fpu=not args.no_dsp_fpu,
            include_branches=not args.no_branch,
        )
        iss = FmxIss(arena_limit=args.arena_limit, r0_hardwired=args.r0_hardwired)
        iss.run(words, linear_mode=True)
        if args.emit_difftest_hex:
            emit_difftest_hex(iss, words, args.emit_difftest_hex)
        text = format_hex(words)
        if args.output:
            with open(args.output, "w", encoding="utf-8", newline="\n") as f:
                f.write(text)
        elif not args.emit_difftest_hex:
            sys.stdout.write(text)
        print(
            f"GOLDEN retired={iss.retired_cnt} trap_oob={int(iss.trap_oob)} "
            f"st_count={len(iss.store_log)} st_checksum=0x{iss.store_checksum:08X} "
            f"br_taken={iss.branch_taken_cnt}",
            file=sys.stderr,
        )
        return 0

    if not args.input:
        parser.error("input .hex file is required unless --self-test or --gen-rand is given")

    with open(args.input, "r", encoding="utf-8") as f:
        words = read_hex(f.read())

    iss = FmxIss(arena_limit=args.arena_limit, r0_hardwired=args.r0_hardwired)
    iss.run(words, linear_mode=args.linear)
    if args.emit_difftest_hex:
        emit_difftest_hex(iss, words, args.emit_difftest_hex)
    print(
        f"GOLDEN retired={iss.retired_cnt} trap_oob={int(iss.trap_oob)} "
        f"st_count={len(iss.store_log)} st_checksum=0x{iss.store_checksum:08X} "
        f"br_taken={iss.branch_taken_cnt}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
