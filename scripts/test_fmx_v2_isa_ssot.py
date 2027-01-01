#!/usr/bin/env python3
"""Contract-scoped unit tests for FMX-DF v2 ISA SSOT & Golden ISS."""

from __future__ import annotations

import subprocess
import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from scripts import gen_isa_ssot
from tools import fmx_v2_defs as defs
from tools.fmx_v2_iss import FmxV2ISS, encode_csr, encode_r, encode_r4, exec_alu_op, f32_to_bits


class TestFmxV2IsaSsot(unittest.TestCase):
    def test_gen_isa_ssot_check_passes(self) -> None:
        proc = subprocess.run(
            [sys.executable, str(REPO_ROOT / "scripts" / "gen_isa_ssot.py"), "--check"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stderr + proc.stdout)

    def test_memory_map_non_overlap_validation(self) -> None:
        # Canonical map must pass
        overlapping = [
            {"name": "A", "base": "0x00000000", "end": "0x000FFFFF"},
            {"name": "B", "base": "0x00080000", "end": "0x001FFFFF"},
        ]
        with self.assertRaises(ValueError):
            gen_isa_ssot.validate_memory_map(overlapping)

        bad_bounds = [{"name": "BAD", "base": "0x20000000", "end": "0x10000000"}]
        with self.assertRaises(ValueError):
            gen_isa_ssot.validate_memory_map(bad_bounds)

        # Verify all canonical regions exist and are disjoint
        items = sorted(defs.SOC_V2_MEMORY_MAP.items(), key=lambda kv: kv[1][0])
        self.assertEqual(
            [name for name, _ in items],
            ["S0", "S1_OPI", "S1_QSPI", "S2_PERIPH", "S3_ACCEL"],
        )
        for i in range(1, len(items)):
            self.assertGreater(items[i][1][0], items[i - 1][1][1])

    def test_locked_ssot_constants(self) -> None:
        self.assertEqual(defs.OP_CUSTOM0, 0x0B)
        self.assertEqual(defs.FUNCT3_FMX_BCHK, 0)
        self.assertEqual(defs.FUNCT3_FMX_BCHKR, 1)
        self.assertEqual(defs.FUNCT3_FMX_BCHK_SPAN, 2)
        self.assertEqual(defs.FUNCT3_FMX_EPREV, 3)

        self.assertEqual(defs.OP_CUSTOM1, 0x2B)
        self.assertEqual(defs.FUNCT3_FMX_MACQ31, 0)
        self.assertEqual(defs.FUNCT3_FMX_QADD32, 1)
        self.assertEqual(defs.FUNCT3_FMX_QSUB32, 2)
        self.assertEqual(defs.FUNCT3_FMX_DOT4S8, 3)

        self.assertEqual(defs.ALU_BCHK, 24)
        self.assertEqual(defs.ALU_BCHKR, 25)
        self.assertEqual(defs.ALU_BCHK_SPAN, 26)

        self.assertEqual(defs.CSR_FFLAGS, 0x001)
        self.assertEqual(defs.CSR_MSTATUS, 0x300)
        self.assertEqual(defs.CSR_MTVEC, 0x305)
        self.assertEqual(defs.CSR_MEPC, 0x341)
        self.assertEqual(defs.CSR_MCAUSE, 0x342)
        self.assertEqual(defs.CSR_MTVAL, 0x343)
        self.assertEqual(defs.CSR_MEPOCH_ACTIVE, 0x7C0)
        self.assertEqual(defs.CSR_MTRAP_FMX, 0x7C1)
        self.assertEqual(defs.CSR_MCAP_ID, 0x7C2)

        self.assertEqual(defs.CAUSE_FMX_BOUNDS, 0x18)
        self.assertEqual(defs.CAUSE_FMX_EPOCH, 0x19)
        self.assertEqual(defs.CAUSE_FMX_CAP_REVOKED, 0x1A)
        self.assertEqual(defs.CAUSE_FMX_CAP_PERM, 0x1B)

        for code in range(8):
            self.assertIn(code, [
                defs.NOC_STATUS_OK,
                defs.NOC_STATUS_ERR_CAP_INVALID,
                defs.NOC_STATUS_ERR_CAP_EPOCH,
                defs.NOC_STATUS_ERR_CAP_BOUNDS,
                defs.NOC_STATUS_ERR_CAP_PERM,
                defs.NOC_STATUS_ERR_UNMAPPED,
                defs.NOC_STATUS_ERR_SLAVE,
                defs.NOC_STATUS_ERR_CAP_SCRUB,
            ])

    def test_x0_hardwired_and_mcap_id_csr(self) -> None:
        iss = FmxV2ISS()
        iss.write_reg(0, 0xDEADBEEF)
        self.assertEqual(iss.read_reg(0), 0)
        self.assertEqual(iss.active_epoch, 1)

        # CSRRW x1, mcap_id, x2
        iss.write_reg(2, 0x0000000A)
        iss.load_words(0x0, [
            encode_csr(defs.CSR_MCAP_ID, 2, 1, 1),
            encode_csr(defs.CSR_MCAP_ID, 0, 2, 3),
        ])
        iss.step()
        iss.step()
        self.assertEqual(iss.read_reg(1), 0)
        self.assertEqual(iss.read_reg(3), 0x0000000A)
        self.assertEqual(iss.read_csr(defs.CSR_MCAP_ID), 0x0000000A)

    def test_custom0_bchk_bchkr_bchk_span(self) -> None:
        iss = FmxV2ISS()
        iss.write_csr(defs.CSR_MTVEC, 0x100)

        # BCHK pass: idx=3 < len=8 -> rd=3
        iss.write_reg(1, 3)
        iss.write_reg(2, 8)
        iss.load_words(0x0, [encode_r(defs.OP_CUSTOM0, 3, defs.FUNCT3_FMX_BCHK, 1, 2)])
        iss.step()
        self.assertEqual(iss.read_reg(3), 3)
        self.assertIsNone(iss.last_trap)

        # BCHK fault: idx=8 >= len=8 -> CAUSE_FMX_BOUNDS
        iss.write_reg(1, 8)
        iss.pc = 0x0
        iss.step()
        self.assertIsNotNone(iss.last_trap)
        self.assertEqual(iss.last_trap[0], defs.CAUSE_FMX_BOUNDS)
        self.assertEqual(iss.pc, 0x100)
        self.assertEqual(iss.read_csr(defs.CSR_MTRAP_FMX), (defs.CAUSE_FMX_BOUNDS << 16) | 1)

        # BCHKR pass: off=5 <= len=8 -> rd=3
        iss.pc = 0x20
        iss.write_reg(1, 5)
        iss.write_reg(2, 8)
        iss.load_words(0x20, [encode_r(defs.OP_CUSTOM0, 4, defs.FUNCT3_FMX_BCHKR, 1, 2)])
        iss.step()
        self.assertEqual(iss.read_reg(4), 3)

        # BCHKR fault: off=9 > len=8
        iss.pc = 0x20
        iss.write_reg(1, 9)
        iss.step()
        self.assertEqual(iss.last_trap[0], defs.CAUSE_FMX_BOUNDS)

        # BCHK_SPAN pass: 0x1000 + 16 <= 0x2000
        iss.pc = 0x40
        iss.write_reg(1, 0x1000)
        iss.write_reg(2, 16)
        iss.write_reg(5, 0x2000)
        iss.load_words(0x40, [encode_r4(defs.OP_CUSTOM0, 6, defs.FUNCT3_FMX_BCHK_SPAN, 1, 2, 5)])
        iss.step()
        self.assertEqual(iss.read_reg(6), 0x1010)
        self.assertIsNone(iss.last_trap)

        # BCHK_SPAN 33-bit carry-safe wraparound fault: 0xFFFF_FFF8 + 16 > 0xFFFF_FFFF
        iss.pc = 0x40
        iss.write_reg(1, 0xFFFFFFF8)
        iss.write_reg(2, 16)
        iss.write_reg(5, 0xFFFFFFFF)
        iss.step()
        self.assertEqual(iss.last_trap[0], defs.CAUSE_FMX_BOUNDS)

        # Direct helper sanity check
        res, fault = exec_alu_op(defs.ALU_BCHK_SPAN, 0xFFFFFFF8, 16, 0xFFFFFFFF)
        self.assertTrue(fault)
        self.assertEqual(res, 0)

    def test_custom0_eprev_reset_wrap_and_skip_zero(self) -> None:
        iss = FmxV2ISS()
        self.assertEqual(iss.active_epoch, 1)

        # Writing 0 directly to mepoch_active coerces to 1
        iss.write_csr(defs.CSR_MEPOCH_ACTIVE, 0)
        self.assertEqual(iss.active_epoch, 1)

        # Auto-increment from 1 -> 2 via FMX.EPREV with rs1=x0 (0)
        iss.load_words(0x0, [encode_r(defs.OP_CUSTOM0, 5, defs.FUNCT3_FMX_EPREV, 0, 0)])
        iss.step()
        self.assertEqual(iss.active_epoch, 2)
        self.assertEqual(iss.read_reg(5), 2)

        # Wraparound 0xFFFF -> 0x0001 (skips 0)
        iss.write_csr(defs.CSR_MEPOCH_ACTIVE, 0xFFFF)
        iss.pc = 0x0
        iss.step()
        self.assertEqual(iss.active_epoch, 1)
        self.assertEqual(iss.read_reg(5), 1)

        # Drain stall while in_flight_mem is True
        iss.in_flight_mem = True
        iss.pc = 0x0
        iss.step()
        self.assertTrue(iss.eprev_stall)
        self.assertEqual(iss.active_epoch, 1)
        self.assertEqual(iss.pc, 0x0)

    def test_custom1_dsp_instructions(self) -> None:
        iss = FmxV2ISS()
        # FMX.MACQ31: (-1.0) * (-1.0) saturates to 0x7FFF_FFFF, plus acc=10 saturates to 0x7FFF_FFFF
        iss.write_reg(1, 0x80000000)
        iss.write_reg(2, 0x80000000)
        iss.write_reg(3, 10)
        # FMX.QADD32: 0x7FFF_FFFF + 1 -> 0x7FFF_FFFF
        iss.write_reg(4, 0x7FFFFFFF)
        iss.write_reg(5, 1)
        # FMX.QSUB32: -2^31 - 1 -> 0x8000_0000
        iss.write_reg(7, 0x80000000)
        iss.write_reg(8, 1)
        # FMX.DOT4S8: [1, -2, 3, -4] . [10, 20, -30, -5] + 5 = 10 - 40 - 90 + 20 + 5 = -95
        iss.write_reg(10, 0xFC03FE01)
        iss.write_reg(11, 0xFBE2140A)
        iss.write_reg(12, 5)

        iss.load_words(0x0, [
            encode_r(defs.OP_CUSTOM1, 3, defs.FUNCT3_FMX_MACQ31, 1, 2),
            encode_r(defs.OP_CUSTOM1, 6, defs.FUNCT3_FMX_QADD32, 4, 5),
            encode_r(defs.OP_CUSTOM1, 9, defs.FUNCT3_FMX_QSUB32, 7, 8),
            encode_r(defs.OP_CUSTOM1, 12, defs.FUNCT3_FMX_DOT4S8, 10, 11),
        ])
        for _ in range(4):
            iss.step()

        self.assertEqual(iss.read_reg(3), 0x7FFFFFFF)
        self.assertEqual(iss.read_reg(6), 0x7FFFFFFF)
        self.assertEqual(iss.read_reg(9), 0x80000000)
        self.assertEqual(iss.read_reg(12), (-95) & 0xFFFFFFFF)

    def test_fpu_and_zcmp_smoke(self) -> None:
        iss = FmxV2ISS()
        iss.fregs[1] = f32_to_bits(1.5)
        iss.fregs[2] = f32_to_bits(2.25)
        iss.load_words(0x0, [
            encode_r(0x53, 3, 0, 1, 2, funct7=0x00),  # FADD.S
            encode_r(0x53, 4, 0, 3, 1, funct7=0x04),  # FSUB.S
            encode_r(0x53, 5, 0, 1, 2, funct7=0x08),  # FMUL.S
        ])
        for _ in range(3):
            iss.step()
        self.assertEqual(iss.fregs[3], f32_to_bits(3.75))
        self.assertEqual(iss.fregs[4], f32_to_bits(2.25))
        self.assertEqual(iss.fregs[5], f32_to_bits(3.375))

        # Zcmp cm.push {ra, s0} (rlist=5 -> 16'b1011_1000_0001_0110) and cm.popretz
        iss.write_reg(2, 0x00001000)
        iss.write_reg(1, 0x00000080)
        iss.write_reg(8, 0xCAFEBABE)
        iss.write_reg(10, 0x12345678)
        iss.write_u16(0x20, 0xB816)  # cm.push rlist=5
        iss.write_u16(0x22, 0xB8D6)  # cm.popretz rlist=5
        iss.pc = 0x20
        iss.write_reg(1, 0x00000080)
        iss.step()
        self.assertEqual(iss.read_reg(2), 0x00000FF0)
        iss.write_reg(8, 0)
        iss.step()
        self.assertEqual(iss.read_reg(2), 0x00001000)
        self.assertEqual(iss.read_reg(8), 0xCAFEBABE)
        self.assertEqual(iss.read_reg(10), 0)
        self.assertEqual(iss.pc, 0x00000080)


if __name__ == "__main__":
    unittest.main(verbosity=2)
