#!/usr/bin/env python3
"""Deterministic random RV32I + FMX custom-0 Difftest generator & comparator.

Generates a self-terminating instruction stream (writing a final XOR digest to
TOHOST 0x0000_FFF0), executes it on the architectural Golden ISS (FmxV2ISS),
emits a byte-per-line Verilog $readmemh image, and optionally verifies an RTL
register dump produced by tb_fmx_c110_runner.
"""

from __future__ import annotations

import argparse
import pathlib
import random
import sys
from typing import Dict, List

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from tools import fmx_v2_defs as defs  # noqa: E402
from tools.fmx_v2_iss import FmxV2ISS  # noqa: E402

TOHOST_ADDR = 0x0000FFF0
SCRATCH_BASE = 0x00004000


def enc_r(funct7: int, rs2: int, rs1: int, funct3: int, rd: int, opcode: int) -> int:
    return (
        ((funct7 & 0x7F) << 25)
        | ((rs2 & 0x1F) << 20)
        | ((rs1 & 0x1F) << 15)
        | ((funct3 & 0x7) << 12)
        | ((rd & 0x1F) << 7)
        | (opcode & 0x7F)
    )


def enc_i(imm12: int, rs1: int, funct3: int, rd: int, opcode: int) -> int:
    return (
        ((imm12 & 0xFFF) << 20)
        | ((rs1 & 0x1F) << 15)
        | ((funct3 & 0x7) << 12)
        | ((rd & 0x1F) << 7)
        | (opcode & 0x7F)
    )


def enc_s(imm12: int, rs2: int, rs1: int, funct3: int, opcode: int) -> int:
    imm = imm12 & 0xFFF
    return (
        (((imm >> 5) & 0x7F) << 25)
        | ((rs2 & 0x1F) << 20)
        | ((rs1 & 0x1F) << 15)
        | ((funct3 & 0x7) << 12)
        | ((imm & 0x1F) << 7)
        | (opcode & 0x7F)
    )


def enc_u(imm20: int, rd: int, opcode: int) -> int:
    return ((imm20 & 0xFFFFF) << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)


def enc_j(imm21: int, rd: int, opcode: int) -> int:
    v = imm21 & 0x1FFFFF
    bit20 = (v >> 20) & 1
    bits10_1 = (v >> 1) & 0x3FF
    bit11 = (v >> 11) & 1
    bits19_12 = (v >> 12) & 0xFF
    return (
        (bit20 << 31)
        | (bits10_1 << 21)
        | (bit11 << 20)
        | (bits19_12 << 12)
        | ((rd & 0x1F) << 7)
        | (opcode & 0x7F)
    )


def enc_b(imm13: int, rs2: int, rs1: int, funct3: int, opcode: int = 0x63) -> int:
    v = imm13 & 0x1FFF
    bit12 = (v >> 12) & 1
    bits10_5 = (v >> 5) & 0x3F
    bits4_1 = (v >> 1) & 0xF
    bit11 = (v >> 11) & 1
    return (
        (bit12 << 31)
        | (bits10_5 << 25)
        | ((rs2 & 0x1F) << 20)
        | ((rs1 & 0x1F) << 15)
        | ((funct3 & 0x7) << 12)
        | (bits4_1 << 8)
        | (bit11 << 7)
        | (opcode & 0x7F)
    )


def generate_stream(seed: int, count: int, core: str = "c110") -> List[int]:
    rng = random.Random(seed)
    words: List[int] = []

    # Reserve x30 as scratch base (0x4000) and x31 as TOHOST pointer (0xFFF0)
    words.append(enc_u(SCRATCH_BASE >> 12, 30, 0x37))  # lui x30, 0x4
    words.append(enc_u(0x10, 31, 0x37))                # lui x31, 0x10000
    words.append(enc_i(-16, 31, 0x0, 31, 0x13))        # addi x31, x31, -16 -> 0xFFF0

    # Initialize x1..x29 with deterministic non-zero seeds
    for r in range(1, 30):
        imm = rng.randint(-1024, 1023)
        words.append(enc_i(imm, 0, 0x0, r, 0x13))  # addi xr, x0, imm

    # Zero 64 bytes of scratchpad so loads are always defined
    for off in range(0, 64, 4):
        words.append(enc_s(off, 0, 30, 0x2, 0x23))  # sw x0, off(x30)

    # Emit random RV32I ALU / shift / memory / safe FMX.BCHK* instructions
    alu_ops = [
        (0x00, 0x0),  # ADD
        (0x20, 0x0),  # SUB
        (0x00, 0x1),  # SLL
        (0x00, 0x2),  # SLT
        (0x00, 0x3),  # SLTU
        (0x00, 0x4),  # XOR
        (0x00, 0x5),  # SRL
        (0x20, 0x5),  # SRA
        (0x00, 0x6),  # OR
        (0x00, 0x7),  # AND
    ]
    immi_ops = [0x0, 0x2, 0x3, 0x4, 0x6, 0x7]  # ADDI/SLTI/SLTIU/XORI/ORI/ANDI

    m_ops = [
        (0x01, 0x0),  # MUL
        (0x01, 0x1),  # MULH
    ]
    bitmanip_ops_c210 = [
        (0x10, 0x2),  # SH1ADD (Zba)
        (0x10, 0x4),  # SH2ADD (Zba)
        (0x05, 0x4),  # MIN    (Zbb)
        (0x05, 0x6),  # MAX    (Zbb)
        (0x14, 0x1),  # BSET   (Zbs)
        (0x24, 0x1),  # BCLR   (Zbs)
    ]
    bitmanip_ops_c320 = [
        (0x10, 0x2),  # SH1ADD (Zba)
        (0x10, 0x4),  # SH2ADD (Zba)
        (0x10, 0x6),  # SH3ADD (Zba)
        (0x20, 0x7),  # ANDN   (Zbb)
        (0x20, 0x6),  # ORN    (Zbb)
        (0x20, 0x4),  # XNOR   (Zbb)
    ]
    bitmanip_ops = bitmanip_ops_c320 if core == "c320" else bitmanip_ops_c210
    branch_f3s = [0x0, 0x1, 0x4, 0x5, 0x6, 0x7]  # BEQ/BNE/BLT/BGE/BLTU/BGEU

    max_kind = 9 if core == "c110" else 11
    for _ in range(count):
        kind = rng.randint(0, max_kind)
        rd = rng.randint(1, 29)
        rs1 = rng.randint(0, 29)
        rs2 = rng.randint(0, 29)
        if kind <= 3:
            f7, f3 = rng.choice(alu_ops)
            words.append(enc_r(f7, rs2, rs1, f3, rd, 0x33))
        elif kind <= 5:
            f3 = rng.choice(immi_ops)
            imm = rng.randint(-2048, 2047)
            words.append(enc_i(imm, rs1, f3, rd, 0x13))
        elif kind == 6:
            # SLLI / SRLI / SRAI
            shamt = rng.randint(0, 31)
            f3, f7 = rng.choice([(0x1, 0x00), (0x5, 0x00), (0x5, 0x20)])
            words.append(enc_r(f7, shamt, rs1, f3, rd, 0x13))
        elif kind == 7:
            # Safe scratchpad SW + LW roundtrip
            off = rng.randrange(0, 64, 4)
            words.append(enc_s(off, rs2, 30, 0x2, 0x23))
            words.append(enc_i(off, 30, 0x2, rd, 0x03))
        elif kind == 8:
            # LUI
            words.append(enc_u(rng.randint(0, 0xFFFFF), rd, 0x37))
        elif kind == 9:
            # Guaranteed-passing FMX.BCHK / FMX.BCHKR (idx < limit)
            idx_v = rng.randint(0, 15)
            lim_v = rng.randint(idx_v + 1, 63)
            words.append(enc_i(idx_v, 0, 0x0, 28, 0x13))  # x28 = idx
            words.append(enc_i(lim_v, 0, 0x0, 29, 0x13))  # x29 = limit
            f3 = rng.choice([defs.FUNCT3_FMX_BCHK, defs.FUNCT3_FMX_BCHKR])
            words.append(enc_r(0x00, 29, 28, f3, rd, defs.OP_CUSTOM0))
        elif kind == 10:
            if core == "c210":
                f7, f3 = rng.choice(m_ops)
                words.append(enc_r(f7, rs2, rs1, f3, rd, 0x33))
            else:
                # c320: Zba/Zbb/Zbs instruction
                f7, f3 = rng.choice(bitmanip_ops)
                words.append(enc_r(f7, rs2, rs1, f3, rd, 0x33))
        else:
            if core == "c210":
                # c210: Zba/Zbb/Zbs instruction
                f7, f3 = rng.choice(bitmanip_ops)
                words.append(enc_r(f7, rs2, rs1, f3, rd, 0x33))
            else:
                # c320: safe forward taken/not-taken branch skipping 1 or 2 ALU ops
                skip_n = rng.choice([1, 2])
                f3 = rng.choice(branch_f3s)
                words.append(enc_b((skip_n + 1) * 4, rs2, rs1, f3))
                for _ in range(skip_n):
                    t_rd = rng.randint(1, 29)
                    t_rs1 = rng.randint(0, 29)
                    t_imm = rng.randint(-128, 127)
                    words.append(enc_i(t_imm, t_rs1, 0x0, t_rd, 0x13))

    # Fold x1..x29 into x1 via XOR to produce TOHOST signature
    for r in range(2, 30):
        words.append(enc_r(0x00, r, 1, 0x4, 1, 0x33))  # xor x1, x1, xr

    # Write signature to TOHOST (0x0000_FFF0) and park
    words.append(enc_s(0, 1, 31, 0x2, 0x23))  # sw x1, 0(x31)
    words.append(enc_j(0, 0, 0x6F))           # jal x0, 0
    return words


def run_golden(words: List[int]) -> Dict[str, int]:
    iss = FmxV2ISS()
    iss.reset(0)
    iss.load_words(0, words)
    # Step until PC hits the final jal x0, 0 self-loop
    halt_pc = (len(words) - 1) * 4
    for _ in range(len(words) + 128):
        if iss.pc == halt_pc:
            break
        iss.step()
    assert iss.pc == halt_pc, f"ISS did not reach halt_pc=0x{halt_pc:x}, stopped at 0x{iss.pc:x}"
    regs = {f"x{i}": iss.read_reg(i) for i in range(32)}
    regs["TOHOST"] = iss.read_u32(TOHOST_ADDR)
    return regs


def write_byte_hex(words: List[int], path: pathlib.Path) -> None:
    lines: List[str] = []
    for w in words:
        lines.append(f"{(w >> 0) & 0xFF:02x}")
        lines.append(f"{(w >> 8) & 0xFF:02x}")
        lines.append(f"{(w >> 16) & 0xFF:02x}")
        lines.append(f"{(w >> 24) & 0xFF:02x}")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def parse_rtl_regs(path: pathlib.Path) -> Dict[str, int]:
    out: Dict[str, int] = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        parts = line.strip().split()
        if len(parts) == 2 and (parts[0].startswith("x") or parts[0] == "TOHOST"):
            out[parts[0]] = int(parts[1], 0)
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description="FMX-DF v2 Golden ISS vs RTL Difftest driver")
    ap.add_argument(
        "--core",
        choices=["c110", "c210", "c320"],
        default="c110",
        help="Target FMX core profile (default: c110)",
    )
    ap.add_argument("--seed", type=int, default=20270101, help="PRNG seed")
    ap.add_argument("--count", type=int, default=300, help="Number of random instruction groups")
    ap.add_argument("--hex-out", type=pathlib.Path, help="Output byte-per-line hex path")
    ap.add_argument("--rtl-regs", type=pathlib.Path, help="RTL register dump to compare against ISS")
    args = ap.parse_args()

    words = generate_stream(args.seed, args.count, core=args.core)
    golden = run_golden(words)

    if args.hex_out:
        write_byte_hex(words, args.hex_out)

    print(
        f"DIFFTEST_GOLDEN: core={args.core} seed={args.seed} inst_words={len(words)} "
        f"expected_tohost=0x{golden['TOHOST']:08x}"
    )

    if args.rtl_regs:
        rtl = parse_rtl_regs(args.rtl_regs)
        mismatches: List[str] = []
        for key in ["TOHOST"] + [f"x{i}" for i in range(32)]:
            g_val = golden[key]
            r_val = rtl.get(key)
            if r_val is None or r_val != g_val:
                mismatches.append(f"  {key}: rtl={r_val if r_val is None else hex(r_val)} exp=0x{g_val:08x}")
        if mismatches:
            print("FAIL: Difftest register mismatch detected:")
            print("\n".join(mismatches))
            return 1
        print(f"PASS: FMX-{args.core.upper()} Difftest matched all 32 GPRs + TOHOST (0x{golden['TOHOST']:08x})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
