#!/usr/bin/env python3
"""Self-contained Python Golden ISS for FMX-DF CPU Family v2.

Supported ISA:
  RV32I + M + C + Zba/Zbb/Zbs + F(FADD.S/FSUB.S/FMUL.S) + Zcmp + custom-0/1

All opcode, ALU, CSR, trap cause, and memory-map constants are imported from
tools/fmx_v2_defs.py (auto-generated from spec/fmx_isa_v2.json).
"""

from __future__ import annotations

import math
import struct
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

_TOOLS_DIR = Path(__file__).resolve().parent
if str(_TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(_TOOLS_DIR))

try:
    from tools import fmx_v2_defs as defs
except ImportError:
    import fmx_v2_defs as defs  # type: ignore[no-redef]

# Standard RV32 major opcodes
OP_LOAD = 0x03
OP_LOAD_FP = 0x07
OP_MISC_MEM = 0x0F
OP_IMM = 0x13
OP_AUIPC = 0x17
OP_STORE = 0x23
OP_STORE_FP = 0x27
OP_REG = 0x33
OP_LUI = 0x37
OP_OP_FP = 0x53
OP_BRANCH = 0x63
OP_JALR = 0x67
OP_JAL = 0x6F
OP_SYSTEM = 0x73

# IEEE-754 binary32 canonical qNaN
FP_QNAN = 0x7FC00000
FFLAGS_NV = 0x10
FFLAGS_DZ = 0x08
FFLAGS_OF = 0x04
FFLAGS_UF = 0x02
FFLAGS_NX = 0x01

# Zcmp register save list mapping (rlist 4..15 per spec)
_ZCMP_BASE_REGS = [1, 8, 9, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27]


def u32(x: int) -> int:
    return x & 0xFFFFFFFF


def s32(x: int) -> int:
    x &= 0xFFFFFFFF
    return x - 0x100000000 if (x & 0x80000000) else x


def s8(x: int) -> int:
    x &= 0xFF
    return x - 0x100 if (x & 0x80) else x


def sext(val: int, bits: int) -> int:
    sign = 1 << (bits - 1)
    mask = (1 << bits) - 1
    val &= mask
    return (val - (1 << bits)) if (val & sign) else val


def clamp_s32(val: int) -> int:
    if val > 0x7FFFFFFF:
        return 0x7FFFFFFF
    if val < -0x80000000:
        return 0x80000000
    return u32(val)


def f32_to_bits(val: float) -> int:
    if math.isnan(val):
        return FP_QNAN
    return struct.unpack("<I", struct.pack("<f", val))[0]


def bits_to_f32(bits: int) -> float:
    return struct.unpack("<f", struct.pack("<I", u32(bits)))[0]


def _f32_is_nan(bits: int) -> bool:
    return ((bits >> 23) & 0xFF) == 0xFF and (bits & 0x7FFFFF) != 0


def _f32_is_snan(bits: int) -> bool:
    return _f32_is_nan(bits) and ((bits & 0x400000) == 0)


def _f32_is_inf(bits: int) -> bool:
    return ((bits >> 23) & 0xFF) == 0xFF and (bits & 0x7FFFFF) == 0


def _f32_is_zero(bits: int) -> bool:
    return (bits & 0x7FFFFFFF) == 0


def fpu_binary32_op(op: str, a_bits: int, b_bits: int) -> Tuple[int, int]:
    """Execute IEEE-754 binary32 FADD.S, FSUB.S, or FMUL.S with RNE & flags."""
    a_bits = u32(a_bits)
    b_bits = u32(b_bits)
    flags = 0

    if _f32_is_snan(a_bits) or _f32_is_snan(b_bits):
        return FP_QNAN, FFLAGS_NV
    if _f32_is_nan(a_bits) or _f32_is_nan(b_bits):
        return FP_QNAN, 0

    a = bits_to_f32(a_bits)
    b = bits_to_f32(b_bits)
    if op == "sub":
        b_bits ^= 0x80000000
        b = -b
        op = "add"

    if op == "add":
        if _f32_is_inf(a_bits) and _f32_is_inf(b_bits) and ((a_bits ^ b_bits) & 0x80000000):
            return FP_QNAN, FFLAGS_NV
        exact = a + b
    elif op == "mul":
        if (_f32_is_inf(a_bits) and _f32_is_zero(b_bits)) or (_f32_is_zero(a_bits) and _f32_is_inf(b_bits)):
            return FP_QNAN, FFLAGS_NV
        exact = a * b
    else:
        raise ValueError(f"Unsupported FP op: {op}")

    res_bits = f32_to_bits(exact)
    if _f32_is_inf(res_bits) and not (_f32_is_inf(a_bits) or _f32_is_inf(b_bits)):
        flags |= FFLAGS_OF | FFLAGS_NX
    elif not _f32_is_inf(res_bits) and not _f32_is_zero(res_bits):
        res_f = bits_to_f32(res_bits)
        if res_f != exact:
            flags |= FFLAGS_NX
            if ((res_bits >> 23) & 0xFF) == 0:
                flags |= FFLAGS_UF
    elif _f32_is_zero(res_bits) and exact != 0.0:
        flags |= FFLAGS_UF | FFLAGS_NX
    return res_bits, flags


def exec_alu_op(alu_op: int, op_a: int, op_b: int, op_c: int = 0) -> Tuple[int, bool]:
    """Mirror of rtl/v2/fmx_v2_alu_bchk.v. Returns (alu_res, bchk_fault)."""
    a = u32(op_a)
    b = u32(op_b)
    c = u32(op_c)
    sh = b & 0x1F
    mask = u32(1 << sh)

    if alu_op == defs.ALU_ADD:
        return u32(a + b), False
    if alu_op == defs.ALU_SUB:
        return u32(a - b), False
    if alu_op == defs.ALU_SLL:
        return u32(a << sh), False
    if alu_op == defs.ALU_SLT:
        return (1 if s32(a) < s32(b) else 0), False
    if alu_op == defs.ALU_SLTU:
        return (1 if a < b else 0), False
    if alu_op == defs.ALU_XOR:
        return u32(a ^ b), False
    if alu_op == defs.ALU_SRL:
        return u32(a >> sh), False
    if alu_op == defs.ALU_SRA:
        return u32(s32(a) >> sh), False
    if alu_op == defs.ALU_OR:
        return u32(a | b), False
    if alu_op == defs.ALU_AND:
        return u32(a & b), False
    # Zba
    if alu_op == defs.ALU_SH1ADD:
        return u32((a << 1) + b), False
    if alu_op == defs.ALU_SH2ADD:
        return u32((a << 2) + b), False
    if alu_op == defs.ALU_SH3ADD:
        return u32((a << 3) + b), False
    # Zbb
    if alu_op == defs.ALU_ANDN:
        return u32(a & (~b)), False
    if alu_op == defs.ALU_ORN:
        return u32(a | (~b)), False
    if alu_op == defs.ALU_XNOR:
        return u32(~(a ^ b)), False
    if alu_op == defs.ALU_MIN:
        return (a if s32(a) < s32(b) else b), False
    if alu_op == defs.ALU_MAX:
        return (b if s32(a) < s32(b) else a), False
    if alu_op == defs.ALU_MINU:
        return (a if a < b else b), False
    if alu_op == defs.ALU_MAXU:
        return (b if a < b else a), False
    # Zbs
    if alu_op == defs.ALU_BSET:
        return u32(a | mask), False
    if alu_op == defs.ALU_BCLR:
        return u32(a & (~mask)), False
    if alu_op == defs.ALU_BINV:
        return u32(a ^ mask), False
    if alu_op == defs.ALU_BEXT:
        return (a >> sh) & 1, False
    # custom-0 bounds checks
    if alu_op == defs.ALU_BCHK:
        fault = a >= b
        return (0 if fault else a), fault
    if alu_op == defs.ALU_BCHKR:
        fault = a > b
        return (0 if fault else u32(b - a)), fault
    if alu_op == defs.ALU_BCHK_SPAN:
        # 33-bit carry-safe span check
        span_end = a + (b & 0xFFFF)
        fault = span_end > c
        return (0 if fault else u32(span_end)), fault
    return 0, False


def macq31(acc_in: int, rs1: int, rs2: int) -> int:
    """Q1.31 saturating multiply-accumulate matching fmx_v2_dsp_fpu.v."""
    a = s32(rs1)
    b = s32(rs2)
    if a == -0x80000000 and b == -0x80000000:
        prod = 0x7FFFFFFF
    else:
        prod = s32((a * b) >> 31)
    return clamp_s32(s32(acc_in) + prod)


def dot4s8(acc_in: int, rs1: int, rs2: int) -> int:
    """4-lane signed int8 dot product accumulate matching fmx_v2_dsp_fpu.v."""
    total = s32(acc_in)
    for i in range(4):
        b1 = s8((rs1 >> (8 * i)) & 0xFF)
        b2 = s8((rs2 >> (8 * i)) & 0xFF)
        total += b1 * b2
    return u32(total)


class FmxV2ISS:
    """Architectural Golden ISS for FMX-DF v2 cores."""

    def __init__(self) -> None:
        self.regs: List[int] = [0] * 32
        self.fregs: List[int] = [0] * 32
        self.pc: int = 0
        self.mem: Dict[int, int] = {}
        self.csrs: Dict[int, int] = dict(defs.CSR_RESET_VALUES)
        self.in_flight_mem: bool = False
        self.eprev_stall: bool = False
        self.last_trap: Optional[Tuple[int, int]] = None
        self.halted: bool = False

    def reset(self, start_pc: int = 0) -> None:
        self.regs = [0] * 32
        self.fregs = [0] * 32
        self.pc = u32(start_pc)
        self.csrs = dict(defs.CSR_RESET_VALUES)
        self.in_flight_mem = False
        self.eprev_stall = False
        self.last_trap = None
        self.halted = False

    def read_reg(self, idx: int) -> int:
        return 0 if idx == 0 else u32(self.regs[idx])

    def write_reg(self, idx: int, val: int) -> None:
        if idx != 0:
            self.regs[idx] = u32(val)

    @property
    def active_epoch(self) -> int:
        return self.csrs[defs.CSR_MEPOCH_ACTIVE] & 0xFFFF

    def read_csr(self, addr: int) -> int:
        return u32(self.csrs.get(addr & 0xFFF, 0))

    def write_csr(self, addr: int, val: int) -> None:
        addr &= 0xFFF
        val = u32(val)
        if addr == defs.CSR_MSTATUS:
            cur = self.csrs[defs.CSR_MSTATUS]
            mie = val & (1 << 3)
            mpie = val & (1 << 7)
            self.csrs[defs.CSR_MSTATUS] = (cur & ~((1 << 3) | (1 << 7) | (3 << 11))) | mie | mpie | (3 << 11)
        elif addr == defs.CSR_MEPC:
            self.csrs[defs.CSR_MEPC] = val & 0xFFFFFFFE
        elif addr == defs.CSR_MEPOCH_ACTIVE:
            ep = val & 0xFFFF
            self.csrs[defs.CSR_MEPOCH_ACTIVE] = defs.FMX_EPOCH_RESET if ep == 0 else ep
        elif addr == defs.CSR_FFLAGS:
            self.csrs[defs.CSR_FFLAGS] = val & 0x1F
        elif addr in self.csrs:
            self.csrs[addr] = val

    def raise_trap(self, cause: int, tval: int, trap_pc: Optional[int] = None) -> None:
        pc_val = self.pc if trap_pc is None else trap_pc
        cause_u = u32(cause)
        tval_u = u32(tval)
        self.csrs[defs.CSR_MEPC] = pc_val & 0xFFFFFFFE
        self.csrs[defs.CSR_MCAUSE] = cause_u
        self.csrs[defs.CSR_MTVAL] = tval_u

        mstatus = self.csrs[defs.CSR_MSTATUS]
        mie = (mstatus >> 3) & 1
        mstatus = (mstatus & ~((1 << 7) | (1 << 3) | (3 << 11))) | (mie << 7) | (3 << 11)
        self.csrs[defs.CSR_MSTATUS] = mstatus

        if defs.CAUSE_FMX_BOUNDS <= cause_u <= defs.CAUSE_FMX_CAP_PERM:
            self.csrs[defs.CSR_MTRAP_FMX] = ((cause_u & 0xFFFF) << 16) | self.active_epoch

        self.last_trap = (cause_u, tval_u)
        self.pc = u32(self.csrs[defs.CSR_MTVEC] & 0xFFFFFFFC)

    def advance_epoch(self, requested: int = 0) -> int:
        """Advance mepoch_active[15:0]; 0 auto-increments with 0xFFFF -> 0x0001."""
        req = requested & 0xFFFF
        if req == 0:
            cur = self.active_epoch
            nxt = defs.FMX_EPOCH_WRAP if cur == defs.FMX_EPOCH_MAX else (cur + 1)
        else:
            nxt = req
        self.csrs[defs.CSR_MEPOCH_ACTIVE] = nxt
        return nxt

    # Memory helpers (little-endian)
    def write_u8(self, addr: int, val: int) -> None:
        self.mem[u32(addr)] = val & 0xFF

    def read_u8(self, addr: int) -> int:
        return self.mem.get(u32(addr), 0)

    def write_u16(self, addr: int, val: int) -> None:
        self.write_u8(addr, val & 0xFF)
        self.write_u8(addr + 1, (val >> 8) & 0xFF)

    def read_u16(self, addr: int) -> int:
        return self.read_u8(addr) | (self.read_u8(addr + 1) << 8)

    def write_u32(self, addr: int, val: int) -> None:
        for i in range(4):
            self.write_u8(addr + i, (val >> (8 * i)) & 0xFF)

    def read_u32(self, addr: int) -> int:
        return (
            self.read_u8(addr)
            | (self.read_u8(addr + 1) << 8)
            | (self.read_u8(addr + 2) << 16)
            | (self.read_u8(addr + 3) << 24)
        )

    def load_bytes(self, addr: int, data: bytes) -> None:
        for i, b in enumerate(data):
            self.write_u8(addr + i, b)

    def load_words(self, addr: int, words: List[int]) -> None:
        for i, w in enumerate(words):
            self.write_u32(addr + 4 * i, w)

    # Instruction execution
    def step(self) -> bool:
        """Fetch and execute a single 16-bit or 32-bit instruction."""
        if self.halted:
            return False

        self.last_trap = None
        self.eprev_stall = False
        cur_pc = self.pc
        half = self.read_u16(cur_pc)

        self.csrs[defs.CSR_MCYCLE] = u32(self.csrs[defs.CSR_MCYCLE] + 1)

        if (half & 0x3) != 0x3:
            # 16-bit compressed (RV32C / Zcmp)
            ok = self._exec_16(half, cur_pc)
            if ok and self.last_trap is None and not self.eprev_stall:
                self.csrs[defs.CSR_MINSTRET] = u32(self.csrs[defs.CSR_MINSTRET] + 1)
            return ok

        inst = self.read_u32(cur_pc)
        ok = self._exec_32(inst, cur_pc)
        if ok and self.last_trap is None and not self.eprev_stall:
            self.csrs[defs.CSR_MINSTRET] = u32(self.csrs[defs.CSR_MINSTRET] + 1)
        return ok

    def run(self, max_steps: int = 1000) -> int:
        steps = 0
        while steps < max_steps and not self.halted:
            if not self.step():
                break
            steps += 1
        return steps

    def _exec_16(self, h: int, cur_pc: int) -> bool:
        # Zcmp detection: 16'b1011_1000_xxxx_xx10
        if (h & 0xFF03) == 0xB802:
            sub = (h >> 6) & 0x3
            rlist = (h >> 2) & 0xF
            if rlist < 4:
                self.raise_trap(2, h, cur_pc)
                return True
            regs_to_rw = _ZCMP_BASE_REGS[: rlist - 3]
            frame_bytes = ((len(regs_to_rw) * 4) + 15) & ~15
            sp = self.read_reg(2)
            if sub == 0:  # cm.push
                new_sp = u32(sp - frame_bytes)
                for idx, rnum in enumerate(regs_to_rw):
                    self.write_u32(u32(new_sp + idx * 4), self.read_reg(rnum))
                self.write_reg(2, new_sp)
                self.pc = u32(cur_pc + 2)
            else:  # cm.pop / cm.popret / cm.popretz
                for idx, rnum in enumerate(regs_to_rw):
                    self.write_reg(rnum, self.read_u32(u32(sp + idx * 4)))
                self.write_reg(2, u32(sp + frame_bytes))
                if sub == 1:  # cm.pop
                    self.pc = u32(cur_pc + 2)
                elif sub == 2:  # cm.popret
                    self.pc = self.read_reg(1) & 0xFFFFFFFE
                else:  # cm.popretz
                    self.write_reg(10, 0)
                    self.pc = self.read_reg(1) & 0xFFFFFFFE
            return True

        quad = h & 0x3
        funct3 = (h >> 13) & 0x7
        rdp = 8 + ((h >> 2) & 0x7)
        rs1p = 8 + ((h >> 7) & 0x7)
        rd = (h >> 7) & 0x1F
        rs2 = (h >> 2) & 0x1F

        if quad == 0:
            if funct3 == 0:  # C.ADDI4SPN
                nzuimm = (
                    (((h >> 5) & 1) << 3)
                    | (((h >> 6) & 1) << 2)
                    | (((h >> 7) & 0xF) << 6)
                    | (((h >> 11) & 0x3) << 4)
                )
                if nzuimm == 0:
                    self.raise_trap(2, h, cur_pc)
                else:
                    self.write_reg(rdp, u32(self.read_reg(2) + nzuimm))
                    self.pc = u32(cur_pc + 2)
                return True
            if funct3 == 2:  # C.LW
                imm = (((h >> 5) & 1) << 6) | (((h >> 6) & 1) << 2) | (((h >> 10) & 0x7) << 3)
                self.write_reg(rdp, self.read_u32(u32(self.read_reg(rs1p) + imm)))
                self.pc = u32(cur_pc + 2)
                return True
            if funct3 == 6:  # C.SW
                imm = (((h >> 5) & 1) << 6) | (((h >> 6) & 1) << 2) | (((h >> 10) & 0x7) << 3)
                self.write_u32(u32(self.read_reg(rs1p) + imm), self.read_reg(rdp))
                self.pc = u32(cur_pc + 2)
                return True
        elif quad == 1:
            if funct3 == 0:  # C.NOP / C.ADDI
                imm = sext((((h >> 12) & 1) << 5) | ((h >> 2) & 0x1F), 6)
                self.write_reg(rd, u32(self.read_reg(rd) + imm))
                self.pc = u32(cur_pc + 2)
                return True
            if funct3 == 1:  # C.JAL
                imm = self._c_j_imm(h)
                self.write_reg(1, u32(cur_pc + 2))
                self.pc = u32(cur_pc + imm)
                return True
            if funct3 == 2:  # C.LI
                imm = sext((((h >> 12) & 1) << 5) | ((h >> 2) & 0x1F), 6)
                self.write_reg(rd, u32(imm))
                self.pc = u32(cur_pc + 2)
                return True
            if funct3 == 3:
                if rd == 2:  # C.ADDI16SP
                    imm = sext(
                        (((h >> 12) & 1) << 9)
                        | (((h >> 6) & 1) << 4)
                        | (((h >> 5) & 1) << 6)
                        | (((h >> 3) & 0x3) << 7)
                        | (((h >> 2) & 1) << 5),
                        10,
                    )
                    self.write_reg(2, u32(self.read_reg(2) + imm))
                else:  # C.LUI
                    imm = sext((((h >> 12) & 1) << 5) | ((h >> 2) & 0x1F), 6) << 12
                    self.write_reg(rd, u32(imm))
                self.pc = u32(cur_pc + 2)
                return True
            if funct3 == 4:
                sub = (h >> 10) & 0x3
                sh = (((h >> 12) & 1) << 5) | ((h >> 2) & 0x1F)
                if sub == 0:  # C.SRLI
                    self.write_reg(rs1p, u32(self.read_reg(rs1p) >> (sh & 0x1F)))
                elif sub == 1:  # C.SRAI
                    self.write_reg(rs1p, u32(s32(self.read_reg(rs1p)) >> (sh & 0x1F)))
                elif sub == 2:  # C.ANDI
                    imm = sext(sh, 6)
                    self.write_reg(rs1p, u32(self.read_reg(rs1p) & imm))
                else:
                    op2 = (h >> 5) & 0x3
                    a = self.read_reg(rs1p)
                    b = self.read_reg(rdp)
                    if op2 == 0:
                        self.write_reg(rs1p, u32(a - b))
                    elif op2 == 1:
                        self.write_reg(rs1p, u32(a ^ b))
                    elif op2 == 2:
                        self.write_reg(rs1p, u32(a | b))
                    else:
                        self.write_reg(rs1p, u32(a & b))
                self.pc = u32(cur_pc + 2)
                return True
            if funct3 == 5:  # C.J
                self.pc = u32(cur_pc + self._c_j_imm(h))
                return True
            if funct3 == 6:  # C.BEQZ
                self.pc = u32(cur_pc + (self._c_b_imm(h) if self.read_reg(rs1p) == 0 else 2))
                return True
            if funct3 == 7:  # C.BNEZ
                self.pc = u32(cur_pc + (self._c_b_imm(h) if self.read_reg(rs1p) != 0 else 2))
                return True
        elif quad == 2:
            if funct3 == 0:  # C.SLLI
                sh = (((h >> 12) & 1) << 5) | ((h >> 2) & 0x1F)
                self.write_reg(rd, u32(self.read_reg(rd) << (sh & 0x1F)))
                self.pc = u32(cur_pc + 2)
                return True
            if funct3 == 2:  # C.LWSP
                imm = (
                    (((h >> 12) & 1) << 5)
                    | (((h >> 4) & 0x7) << 2)
                    | (((h >> 2) & 0x3) << 6)
                )
                self.write_reg(rd, self.read_u32(u32(self.read_reg(2) + imm)))
                self.pc = u32(cur_pc + 2)
                return True
            if funct3 == 4:
                bit12 = (h >> 12) & 1
                if bit12 == 0 and rs2 == 0:  # C.JR
                    self.pc = self.read_reg(rd) & 0xFFFFFFFE
                elif bit12 == 0 and rs2 != 0:  # C.MV
                    self.write_reg(rd, self.read_reg(rs2))
                    self.pc = u32(cur_pc + 2)
                elif bit12 == 1 and rd == 0 and rs2 == 0:  # C.EBREAK
                    self.halted = True
                elif bit12 == 1 and rs2 == 0:  # C.JALR
                    target = self.read_reg(rd) & 0xFFFFFFFE
                    self.write_reg(1, u32(cur_pc + 2))
                    self.pc = target
                else:  # C.ADD
                    self.write_reg(rd, u32(self.read_reg(rd) + self.read_reg(rs2)))
                    self.pc = u32(cur_pc + 2)
                return True
            if funct3 == 6:  # C.SWSP
                imm = (((h >> 9) & 0xF) << 2) | (((h >> 7) & 0x3) << 6)
                self.write_u32(u32(self.read_reg(2) + imm), self.read_reg(rs2))
                self.pc = u32(cur_pc + 2)
                return True

        self.raise_trap(2, h, cur_pc)
        return True

    @staticmethod
    def _c_j_imm(h: int) -> int:
        imm = (
            (((h >> 12) & 1) << 11)
            | (((h >> 11) & 1) << 4)
            | (((h >> 9) & 0x3) << 8)
            | (((h >> 8) & 1) << 10)
            | (((h >> 7) & 1) << 6)
            | (((h >> 6) & 1) << 7)
            | (((h >> 3) & 0x7) << 1)
            | (((h >> 2) & 1) << 5)
        )
        return sext(imm, 12)

    @staticmethod
    def _c_b_imm(h: int) -> int:
        imm = (
            (((h >> 12) & 1) << 8)
            | (((h >> 10) & 0x3) << 3)
            | (((h >> 5) & 0x3) << 6)
            | (((h >> 3) & 0x3) << 1)
            | (((h >> 2) & 1) << 5)
        )
        return sext(imm, 9)

    def _exec_32(self, inst: int, cur_pc: int) -> bool:
        opcode = inst & 0x7F
        rd = (inst >> 7) & 0x1F
        funct3 = (inst >> 12) & 0x7
        rs1 = (inst >> 15) & 0x1F
        rs2 = (inst >> 20) & 0x1F
        rs3 = (inst >> 27) & 0x1F
        funct7 = (inst >> 25) & 0x7F
        a = self.read_reg(rs1)
        b = self.read_reg(rs2)
        next_pc = u32(cur_pc + 4)

        if opcode == defs.OP_CUSTOM0:
            if funct3 == defs.FUNCT3_FMX_BCHK:
                res, fault = exec_alu_op(defs.ALU_BCHK, a, b)
                if fault:
                    self.raise_trap(defs.CAUSE_FMX_BOUNDS, a, cur_pc)
                else:
                    self.write_reg(rd, res)
                    self.pc = next_pc
                return True
            if funct3 == defs.FUNCT3_FMX_BCHKR:
                res, fault = exec_alu_op(defs.ALU_BCHKR, a, b)
                if fault:
                    self.raise_trap(defs.CAUSE_FMX_BOUNDS, a, cur_pc)
                else:
                    self.write_reg(rd, res)
                    self.pc = next_pc
                return True
            if funct3 == defs.FUNCT3_FMX_BCHK_SPAN:
                limit = self.read_reg(rs3)
                res, fault = exec_alu_op(defs.ALU_BCHK_SPAN, a, b, limit)
                if fault:
                    self.raise_trap(defs.CAUSE_FMX_BOUNDS, u32(a + (b & 0xFFFF)), cur_pc)
                else:
                    self.write_reg(rd, res)
                    self.pc = next_pc
                return True
            if funct3 == defs.FUNCT3_FMX_EPREV:
                if self.in_flight_mem:
                    self.eprev_stall = True
                    return True
                new_ep = self.advance_epoch(a & 0xFFFF)
                self.write_reg(rd, new_ep)
                self.pc = next_pc
                return True
            self.raise_trap(2, inst, cur_pc)
            return True

        if opcode == defs.OP_CUSTOM1:
            if funct3 == defs.FUNCT3_FMX_MACQ31:
                self.write_reg(rd, macq31(self.read_reg(rd), a, b))
                self.pc = next_pc
                return True
            if funct3 == defs.FUNCT3_FMX_QADD32:
                self.write_reg(rd, clamp_s32(s32(a) + s32(b)))
                self.pc = next_pc
                return True
            if funct3 == defs.FUNCT3_FMX_QSUB32:
                self.write_reg(rd, clamp_s32(s32(a) - s32(b)))
                self.pc = next_pc
                return True
            if funct3 == defs.FUNCT3_FMX_DOT4S8:
                self.write_reg(rd, dot4s8(self.read_reg(rd), a, b))
                self.pc = next_pc
                return True
            self.raise_trap(2, inst, cur_pc)
            return True

        if opcode == OP_LUI:
            self.write_reg(rd, inst & 0xFFFFF000)
            self.pc = next_pc
            return True
        if opcode == OP_AUIPC:
            self.write_reg(rd, u32(cur_pc + (inst & 0xFFFFF000)))
            self.pc = next_pc
            return True
        if opcode == OP_JAL:
            imm = (
                (((inst >> 31) & 1) << 20)
                | (((inst >> 12) & 0xFF) << 12)
                | (((inst >> 20) & 1) << 11)
                | (((inst >> 21) & 0x3FF) << 1)
            )
            self.write_reg(rd, next_pc)
            self.pc = u32(cur_pc + sext(imm, 21))
            return True
        if opcode == OP_JALR:
            imm = sext((inst >> 20) & 0xFFF, 12)
            target = u32(a + imm) & 0xFFFFFFFE
            self.write_reg(rd, next_pc)
            self.pc = target
            return True
        if opcode == OP_BRANCH:
            imm = (
                (((inst >> 31) & 1) << 12)
                | (((inst >> 7) & 1) << 11)
                | (((inst >> 25) & 0x3F) << 5)
                | (((inst >> 8) & 0xF) << 1)
            )
            taken = (
                (funct3 == 0 and a == b)
                or (funct3 == 1 and a != b)
                or (funct3 == 4 and s32(a) < s32(b))
                or (funct3 == 5 and s32(a) >= s32(b))
                or (funct3 == 6 and a < b)
                or (funct3 == 7 and a >= b)
            )
            self.pc = u32(cur_pc + sext(imm, 13)) if taken else next_pc
            return True
        if opcode == OP_LOAD:
            addr = u32(a + sext((inst >> 20) & 0xFFF, 12))
            if funct3 == 0:
                self.write_reg(rd, u32(sext(self.read_u8(addr), 8)))
            elif funct3 == 1:
                self.write_reg(rd, u32(sext(self.read_u16(addr), 16)))
            elif funct3 == 2:
                self.write_reg(rd, self.read_u32(addr))
            elif funct3 == 4:
                self.write_reg(rd, self.read_u8(addr))
            elif funct3 == 5:
                self.write_reg(rd, self.read_u16(addr))
            self.pc = next_pc
            return True
        if opcode == OP_STORE:
            imm = (((inst >> 25) & 0x7F) << 5) | ((inst >> 7) & 0x1F)
            addr = u32(a + sext(imm, 12))
            if funct3 == 0:
                self.write_u8(addr, b)
            elif funct3 == 1:
                self.write_u16(addr, b)
            elif funct3 == 2:
                self.write_u32(addr, b)
            self.pc = next_pc
            return True
        if opcode == OP_LOAD_FP and funct3 == 2:  # FLW
            addr = u32(a + sext((inst >> 20) & 0xFFF, 12))
            self.fregs[rd] = self.read_u32(addr)
            self.pc = next_pc
            return True
        if opcode == OP_STORE_FP and funct3 == 2:  # FSW
            imm = (((inst >> 25) & 0x7F) << 5) | ((inst >> 7) & 0x1F)
            addr = u32(a + sext(imm, 12))
            self.write_u32(addr, self.fregs[rs2])
            self.pc = next_pc
            return True
        if opcode == OP_OP_FP:
            if funct7 == 0x00:  # FADD.S
                res, fl = fpu_binary32_op("add", self.fregs[rs1], self.fregs[rs2])
                self.fregs[rd] = res
                self.csrs[defs.CSR_FFLAGS] = (self.csrs[defs.CSR_FFLAGS] | fl) & 0x1F
                self.pc = next_pc
                return True
            if funct7 == 0x04:  # FSUB.S
                res, fl = fpu_binary32_op("sub", self.fregs[rs1], self.fregs[rs2])
                self.fregs[rd] = res
                self.csrs[defs.CSR_FFLAGS] = (self.csrs[defs.CSR_FFLAGS] | fl) & 0x1F
                self.pc = next_pc
                return True
            if funct7 == 0x08:  # FMUL.S
                res, fl = fpu_binary32_op("mul", self.fregs[rs1], self.fregs[rs2])
                self.fregs[rd] = res
                self.csrs[defs.CSR_FFLAGS] = (self.csrs[defs.CSR_FFLAGS] | fl) & 0x1F
                self.pc = next_pc
                return True
            if funct7 == 0x70 and rs2 == 0 and funct3 == 0:  # FMV.X.W
                self.write_reg(rd, self.fregs[rs1])
                self.pc = next_pc
                return True
            if funct7 == 0x78 and rs2 == 0 and funct3 == 0:  # FMV.W.X
                self.fregs[rd] = a
                self.pc = next_pc
                return True
            self.raise_trap(2, inst, cur_pc)
            return True
        if opcode == OP_IMM:
            imm = sext((inst >> 20) & 0xFFF, 12)
            sh = rs2
            if funct3 == 0:
                res, _ = exec_alu_op(defs.ALU_ADD, a, imm)
            elif funct3 == 1:
                if funct7 == 0x00:
                    res, _ = exec_alu_op(defs.ALU_SLL, a, sh)
                elif funct7 == 0x14:
                    res, _ = exec_alu_op(defs.ALU_BSET, a, sh)
                elif funct7 == 0x24:
                    res, _ = exec_alu_op(defs.ALU_BCLR, a, sh)
                elif funct7 == 0x34:
                    res, _ = exec_alu_op(defs.ALU_BINV, a, sh)
                else:
                    self.raise_trap(2, inst, cur_pc)
                    return True
            elif funct3 == 2:
                res, _ = exec_alu_op(defs.ALU_SLT, a, imm)
            elif funct3 == 3:
                res, _ = exec_alu_op(defs.ALU_SLTU, a, imm)
            elif funct3 == 4:
                res, _ = exec_alu_op(defs.ALU_XOR, a, imm)
            elif funct3 == 5:
                if funct7 == 0x00:
                    res, _ = exec_alu_op(defs.ALU_SRL, a, sh)
                elif funct7 == 0x20:
                    res, _ = exec_alu_op(defs.ALU_SRA, a, sh)
                elif funct7 == 0x24:
                    res, _ = exec_alu_op(defs.ALU_BEXT, a, sh)
                else:
                    self.raise_trap(2, inst, cur_pc)
                    return True
            elif funct3 == 6:
                res, _ = exec_alu_op(defs.ALU_OR, a, imm)
            else:
                res, _ = exec_alu_op(defs.ALU_AND, a, imm)
            self.write_reg(rd, res)
            self.pc = next_pc
            return True
        if opcode == OP_REG:
            res = self._exec_op_reg(funct7, funct3, a, b)
            if res is None:
                self.raise_trap(2, inst, cur_pc)
            else:
                self.write_reg(rd, res)
                self.pc = next_pc
            return True
        if opcode == OP_MISC_MEM:
            self.pc = next_pc
            return True
        if opcode == OP_SYSTEM:
            if funct3 == 0:
                if inst == 0x00000073:  # ECALL
                    self.raise_trap(11, 0, cur_pc)
                elif inst == 0x00100073:  # EBREAK
                    self.halted = True
                elif inst == 0x30200073:  # MRET
                    ms = self.csrs[defs.CSR_MSTATUS]
                    mpie = (ms >> 7) & 1
                    ms = (ms & ~((1 << 3) | (1 << 7) | (3 << 11))) | (mpie << 3) | (1 << 7) | (3 << 11)
                    self.csrs[defs.CSR_MSTATUS] = ms
                    self.pc = self.csrs[defs.CSR_MEPC] & 0xFFFFFFFE
                else:
                    self.raise_trap(2, inst, cur_pc)
                return True
            csr_addr = (inst >> 20) & 0xFFF
            old = self.read_csr(csr_addr)
            src = rs1 if (funct3 & 4) else a
            sub = funct3 & 3
            if sub == 1:  # CSRRW(I)
                self.write_csr(csr_addr, src)
            elif sub == 2:  # CSRRS(I)
                if rs1 != 0:
                    self.write_csr(csr_addr, old | src)
            elif sub == 3:  # CSRRC(I)
                if rs1 != 0:
                    self.write_csr(csr_addr, old & (~src))
            self.write_reg(rd, old)
            self.pc = next_pc
            return True

        self.raise_trap(2, inst, cur_pc)
        return True

    def _exec_op_reg(self, funct7: int, funct3: int, a: int, b: int) -> Optional[int]:
        if funct7 == 0x01:  # M extension
            sa, sb = s32(a), s32(b)
            if funct3 == 0:
                return u32(sa * sb)
            if funct3 == 1:
                return u32((sa * sb) >> 32)
            if funct3 == 2:
                return u32((sa * b) >> 32)
            if funct3 == 3:
                return u32((a * b) >> 32)
            if funct3 == 4:  # DIV
                if b == 0:
                    return 0xFFFFFFFF
                if sa == -0x80000000 and sb == -1:
                    return 0x80000000
                q = abs(sa) // abs(sb)
                return u32(-q if (sa < 0) ^ (sb < 0) else q)
            if funct3 == 5:  # DIVU
                return 0xFFFFFFFF if b == 0 else u32(a // b)
            if funct3 == 6:  # REM
                if b == 0:
                    return a
                if sa == -0x80000000 and sb == -1:
                    return 0
                r = abs(sa) % abs(sb)
                return u32(-r if sa < 0 else r)
            if funct3 == 7:  # REMU
                return a if b == 0 else u32(a % b)

        op_map = {
            (0x00, 0): defs.ALU_ADD,
            (0x20, 0): defs.ALU_SUB,
            (0x00, 1): defs.ALU_SLL,
            (0x00, 2): defs.ALU_SLT,
            (0x00, 3): defs.ALU_SLTU,
            (0x00, 4): defs.ALU_XOR,
            (0x00, 5): defs.ALU_SRL,
            (0x20, 5): defs.ALU_SRA,
            (0x00, 6): defs.ALU_OR,
            (0x00, 7): defs.ALU_AND,
            # Zba
            (0x10, 2): defs.ALU_SH1ADD,
            (0x10, 4): defs.ALU_SH2ADD,
            (0x10, 6): defs.ALU_SH3ADD,
            # Zbb
            (0x20, 7): defs.ALU_ANDN,
            (0x20, 6): defs.ALU_ORN,
            (0x20, 4): defs.ALU_XNOR,
            (0x05, 4): defs.ALU_MIN,
            (0x05, 6): defs.ALU_MAX,
            (0x05, 5): defs.ALU_MINU,
            (0x05, 7): defs.ALU_MAXU,
            # Zbs
            (0x14, 1): defs.ALU_BSET,
            (0x24, 1): defs.ALU_BCLR,
            (0x34, 1): defs.ALU_BINV,
            (0x24, 5): defs.ALU_BEXT,
        }
        alu_op = op_map.get((funct7, funct3))
        if alu_op is None:
            return None
        res, _ = exec_alu_op(alu_op, a, b)
        return res


def encode_r(opcode: int, rd: int, funct3: int, rs1: int, rs2: int, funct7: int = 0) -> int:
    return ((funct7 & 0x7F) << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | ((funct3 & 0x7) << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)


def encode_r4(opcode: int, rd: int, funct3: int, rs1: int, rs2: int, rs3: int, funct2: int = 0) -> int:
    return ((rs3 & 0x1F) << 27) | ((funct2 & 0x3) << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | ((funct3 & 0x7) << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)


def encode_csr(csr: int, rs1: int, funct3: int, rd: int) -> int:
    return ((csr & 0xFFF) << 20) | ((rs1 & 0x1F) << 15) | ((funct3 & 0x7) << 12) | ((rd & 0x1F) << 7) | OP_SYSTEM


if __name__ == "__main__":
    iss = FmxV2ISS()
    print(f"FMX-DF v2 Golden ISS loaded (schema {defs.SCHEMA_VERSION}, epoch reset={iss.active_epoch})")
