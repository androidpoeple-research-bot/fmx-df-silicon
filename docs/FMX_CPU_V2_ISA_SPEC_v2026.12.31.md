# FMX-DF CPU Family v2 — Authoritative ISA Specification (`v2026.12.31-isa2.0`)

**Release Tag:** `v2026.12.31-isa2.0`
**Binary Contract:** `ISA 2.0.0` (RISC-V RV32 base + FMX v2 security/DSP extensions)
**Status:** Locked Shared Leaf Contract
**Supersedes:** `FMX-DF ISA v1.1` (`docs/ISA_SPEC_v2026.12.31-isa1.1.md`)

---

## 1. Core Tier Matrix

| Tier | ISA Profile | Issue Width | Key Features |
|---|---|---:|---|
| **FMX-Nano v2** | `RV32IC` (+ minimal M-mode CSRs & epoch wire) | 1-issue | Ultra-low-area embedded core, 16-bit compressed instructions |
| **FMX-Pro v2** | `RV32IMCB + F + Zcmp + custom-0 + custom-1` | 1-issue | Full DSP/FP32, Zba/Zbb/Zbs, push/pop sequences, hardware bounds & epoch |
| **FMX-Ultra v2** | `RV32IMCB + F + Zcmp + custom-0 + custom-1` | 2-issue (Slot-0 serialized Zcmp) | High-IPC dual-issue core with unified leaf datapath |

- **Register File:** 32 × 32-bit GPRs (`x0`–`x31`), with **`x0` hardwired to `0`** (migrated from v1.1 soft `r0`).
- **PC Alignment:** `IALIGN = 16` (supports mixed 16-bit RV32C/Zcmp and 32-bit RV32I instructions). `mepc[0]` is hardwired to `1'b0`.
- **Byte Order:** Little-endian.

---

## 2. Locked Custom Opcodes

### 2.1 `custom-0` (`opcode = 7'b0001011 = 0x0B`) — Security & Epoch Control

| Instruction | Encoding / `funct3` | Semantics | Fault / Stall Behavior |
|---|---|---|---|
| `FMX.BCHK rd, rs1, rs2` | `funct3 = 3'b000` | Unsigned index check: `idx = rs1`, `len = rs2`. If `idx >= len`, trap; else `rd = idx`. | Raises `mcause = 0x18` (`FMX_BOUNDS`) if `rs1 >= rs2` |
| `FMX.BCHKR rd, rs1, rs2` | `funct3 = 3'b001` | Unsigned range-remaining check: `off = rs1`, `len = rs2`. If `off > len`, trap; else `rd = len - off`. | Raises `mcause = 0x18` (`FMX_BOUNDS`) if `rs1 > rs2` |
| `FMX.BCHK_SPAN rd, rs1, rs2` | `funct3 = 3'b010` | 33-bit carry-safe span check: `span_end[32:0] = {1'b0, rs1} + {17'd0, rs2[15:0]}`, `limit_ext = {1'b0, limit}`. If `span_end > limit_ext`, trap; else `rd = span_end[31:0]`. | Raises `mcause = 0x18` (`FMX_BOUNDS`) on overflow/OOB |
| `FMX.EPREV rs1` | `funct3 = 3'b011` | Atomic memory-drain and `mepoch_active[15:0]` advance. If `rs1[15:0] == 0`, hardware auto-increments skipping `0` (`0xFFFF -> 0x0001`). | Asserts `eprev_stall = 1` while `in_flight_mem == 1` |

**33-bit Carry-Safe Span Check (`FMX.BCHK_SPAN`, `funct3 = 3'b010`, `alu_op = 26`):**
```text
span_end[32:0]  = {1'b0, base_plus_off[31:0]} + {17'd0, width[15:0]}
limit_ext[32:0] = {1'b0, limit[31:0]}
bchk_fault      = (span_end > limit_ext)
```
This eliminates 32-bit unsigned wraparound escapes when `base + off + width >= 2^32`. `FMX.WGST` from v1.1 is **DELETED** in ISA v2.0.

### 2.2 `custom-1` (`opcode = 7'b0101011 = 0x2B`) — Saturating DSP & Packed Dot Product

| Instruction | `funct3` | Semantics |
|---|---|---|
| `FMX.MACQ31 rd, rs1, rs2` | `3'b000` | Signed Q1.31 saturating multiply-accumulate: `prod = Q31(rs1 * rs2)` (with `-1 * -1` saturated to `0x7FFF_FFFF`), `rd = sat32(acc_in + prod)` |
| `FMX.QADD32 rd, rs1, rs2` | `3'b001` | Signed 32-bit saturating add: `rd = clamp($signed(rs1) + $signed(rs2), -2^31, 2^31 - 1)` |
| `FMX.QSUB32 rd, rs1, rs2` | `3'b010` | Signed 32-bit saturating sub: `rd = clamp($signed(rs1) - $signed(rs2), -2^31, 2^31 - 1)` |
| `FMX.DOT4S8 rd, rs1, rs2` | `3'b011` | 4-lane signed `int8` dot product + accumulator: `rd = acc_in + Σ_{i=0..3} sext(rs1[8i+7:8i]) * sext(rs2[8i+7:8i])` |

---

## 3. Trap Cause (`mcause`) Exact Mapping

| `mcause` | Name | Trigger Condition | `mtval` / `mtrap_fmx` |
|---:|---|---|---|
| `0x18` | `FMX_BOUNDS` | `FMX.BCHK`, `FMX.BCHKR`, `FMX_BCHK_SPAN`, or arena bounds failure | Failing address/index; `mtrap_fmx = {16'h0018, active_epoch}` |
| `0x19` | `FMX_EPOCH_MISMATCH` | Memory/Cap-NoC response epoch does not match request epoch | Transaction metadata; `mtrap_fmx = {16'h0019, active_epoch}` |
| `0x1A` | `FMX_EPOCH_REVOKED` | Access targets a revoked epoch | Revoked epoch/address; `mtrap_fmx = {16'h001A, active_epoch}` |
| `0x1B` | `FMX_ZCMP_FAULT` | Fault or abort during `cm.push`/`cm.pop`/`cm.popret`/`cm.popretz` | Failing transfer addr; `mepc = zcmp_pc` (restartable); `mtrap_fmx = {16'h001B, active_epoch}` |

---

## 4. Machine-Mode CSR Map

| Address | Name | Access | Reset Value | Description |
|---:|---|---|---:|---|
| `0x001` | `fflags` | RW | `0x0000_0000` | IEEE-754 exception flags `{NV, DZ, OF, UF, NX}` |
| `0x300` | `mstatus` | RW | `0x0000_1800` | MIE (`[3]`), MPIE (`[7]`), MPP (`[12:11] = 2'b11`) |
| `0x305` | `mtvec` | RW | `0x0000_0000` | Trap vector base & mode |
| `0x341` | `mepc` | RW | `0x0000_0000` | Exception PC (`[0]` hardwired to `0`) |
| `0x342` | `mcause` | RW | `0x0000_0000` | Trap cause code |
| `0x343` | `mtval` | RW | `0x0000_0000` | Trap value |
| `0x7C0` | `mepoch_active` | RW | `0x0000_0001` | Active `epoch[15:0]` (value `0` reserved/forbidden; coerced to `1` on direct write) |
| `0x7C1` | `mtrap_fmx` | RW | `0x0000_0000` | Latches `{trap_cause[15:0], active_epoch[15:0]}` on FMX traps (`0x18..0x1B`) |
| `0x7C2` | `mcap_id` | RW | `0x0000_0000` | Active Capability Register File ID |
| `0xB00` | `mcycle` | RW | `0x0000_0000` | Lower 32 bits of cycle counter |
| `0xB02` | `minstret` | RW | `0x0000_0000` | Lower 32 bits of retired instruction counter |

**Commit Priority Rule:** `trap_taken` **strictly overrides** `csr_wr_en` and `mret_taken` in the same cycle.

---

## 5. Atomic `epoch[15:0]` LSU / Cap-NoC Contract

1. **Non-Zero Invariant:** `active_epoch[15:0]` is strictly in `[16'h0001, 16'hFFFF]`. `16'h0000` is reserved as invalid/uninitialized and is skipped on wrap (`0xFFFF -> 0x0001`).
2. **Atomic Tagging:** `active_epoch[15:0]` is driven atomically onto **every** LSU, MSHR, and Cap-NoC read and write transaction.
3. **Drain-Before-Advance (`FMX.EPREV`):**
   - While `eprev_req && in_flight_mem`, `fmx_v2_csr_epoch` asserts `eprev_stall = 1'b1`.
   - No new epoch value becomes visible until `in_flight_mem == 1'b0`.
   - Once drained (and `!trap_taken`), `active_epoch` advances atomically and `eprev_done` pulses high for exactly 1 cycle.

---

## 6. Base & Standard Extensions Summary

### 6.1 `RV32C` Compressed Instruction Set (Expanded by `fmx_v2_rvc_dec`)
Supported 16-bit instructions:
`C.ADDI4SPN`, `C.LW`, `C.SW`, `C.NOP`, `C.ADDI`, `C.JAL`, `C.LI`, `C.ADDI16SP`, `C.LUI`, `C.SRLI`, `C.SRAI`, `C.ANDI`, `C.SUB`, `C.XOR`, `C.OR`, `C.AND`, `C.J`, `C.BEQZ`, `C.BNEZ`, `C.SLLI`, `C.LWSP`, `C.JR`, `C.MV`, `C.EBREAK`, `C.JALR`, `C.ADD`, `C.SWSP`.

### 6.2 `Zba / Zbb / Zbs` Bit Manipulation (in `fmx_v2_alu_bchk`)
- `Zba`: `SH1ADD`, `SH2ADD`, `SH3ADD`
- `Zbb`: `ANDN`, `ORN`, `XNOR`, `MIN`, `MAX`, `MINU`, `MAXU`
- `Zbs`: `BSET`, `BCLR`, `BINV`, `BEXT`

### 6.3 `M` Extension (in `fmx_v2_dsp_fpu`)
- Single-issue/pipelined multiply: `MUL`, `MULH`, `MULHU`
- Iterative 32-cycle non-blocking divide/remainder: `DIV`, `DIVU`, `REM`, `REMU` (RISC-V divide-by-zero and signed overflow semantics enforced)

### 6.4 `F` Extension — IEEE-754 binary32 Subset (in `fmx_v2_dsp_fpu`)
- Instructions: `FADD.S`, `FSUB.S`, `FMUL.S`
- Full 24-bit (28-bit internal G/R/S) leading-zero normalization (fixes legacy v1.1 1-bit shift bug)
- Round-to-Nearest-Even (RNE)
- Exact handling of quiet/signaling NaN (canonical qNaN `0x7FC0_0000`), `±Inf`, `±0`
- Exception flags: `fflags = {NV, DZ, OF, UF, NX}`

### 6.5 `Zcmp` Push/Pop Sequences (in `fmx_v2_zcmp_fsm`)
- Detection pattern: `16'b1011_1000_xxxx_xx10` (`zcmp_inst[7:6]`: `00=cm.push`, `01=cm.pop`, `10=cm.popret`, `11=cm.popretz`; `zcmp_inst[5:2]`: `rlist[3:0]`, mapping `ra`, `s0..s11`).
- **Slot-0 Serialized:** `active == 1'b1` blocks Slot 1 on dual-issue Ultra.
- **Atomic `sp` Commit:** `sp_commit_en` is asserted **only** on the terminal micro-op when `!fault_or_irq`.
- **Restartable Exceptions:** `zcmp_pc` is latched at entry; any `fault_or_irq` aborts immediately without committing `sp`, leaving the instruction restartable at `mepc = zcmp_pc`.
- **RAS Integrity:** `ras_pop_ok` is asserted **only** on the terminal fault-free micro-op of `cm.popret`/`cm.popretz`.
- **Zero Return:** `a0_zero_en` is asserted on the terminal fault-free micro-op of `cm.popretz`.

---

## 7. Shared Leaf Module Map (`rtl/v2/`)

| Module | File | Role |
|---|---|---|
| `fmx_v2_rvc_dec` | `rtl/v2/fmx_v2_rvc_dec.v` | RV32C 16→32-bit expander + `is_32b` + `is_zcmp` + `illegal_c` |
| `fmx_v2_alu_bchk` | `rtl/v2/fmx_v2_alu_bchk.v` | RV32I + Zba/Zbb/Zbs ALU + 33-bit carry-safe `FMX.BCHK`/`BCHKR`/`SPAN` |
| `fmx_v2_csr_epoch` | `rtl/v2/fmx_v2_csr_epoch.v` | M-mode CSRs + strict trap priority + atomic `FMX.EPREV` drain/advance |
| `fmx_v2_dsp_fpu` | `rtl/v2/fmx_v2_dsp_fpu.v` | `M` ext + `custom-1` DSP + IEEE-754 binary32 `FADD_S`/`FSUB_S`/`FMUL_S` |
| `fmx_v2_zcmp_fsm` | `rtl/v2/fmx_v2_zcmp_fsm.v` | Slot-0 serialized `Zcmp` FSM with atomic `sp` commit & `ras_pop_ok` |
