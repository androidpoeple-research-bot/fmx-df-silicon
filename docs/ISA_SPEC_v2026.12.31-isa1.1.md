# FMX-DF ISA Reference Manual (`v2026.12.31-isa1.1`)

**Release Tag (GOV-08):** `v2026.12.31-isa1.1`  
**Binary Contract (Layer-2 SemVer):** `ISA 1.1.0`  
**Status:** Implementation Complete (`docs/calver-isa-versioning`, aligned with `origin/main` `135dd06`)  
**Compatibility:** 100% binary backward-compatible with FMX-DF ISA v1.0 (`OP_NOP = 0` .. `OP_BNE = 12`, `rd = 0` for `BNE`)  
**Total Instructions:** 36 orthogonal instructions (13 base v1.0 + 23 new v1.1)

### Versioning Policy (Timestamp-First CalVer + Binary SemVer)

- **Layer 1 — Timestamp-First Release Tag (`GOV-08`):** Human-facing documentation, assembler release banners, and repository release tags follow `vYYYY.MM.DD-<suffix>` (e.g., `v2026.12.31-isa1.1`).
- **Layer 2 — Internal Binary SemVer Contract:** Machine-level instruction encoding compatibility is tracked with `ISA 1.1.0` (`major.minor.patch`). Backward-compatible opcode/sub-op additions increment `minor`; breaking encoding changes increment `major`.
- **Verification CLI:** `python3 tools/fmx_asm.py --version` prints `fmx_asm v2026.12.31-isa1.1 (ISA 1.1.0)`.

---

## 1. Register File & Architectural State

- **32 general-purpose 32-bit registers:** `r0`–`r31`.
- **Important:** `r0` is **NOT** hardwired to zero in `rtl/fmx_df_family.v`. All registers `r0`–`r31` are writable and initialized to `0x0000_0000` on asynchronous reset (`!rst_n`).
- **Arena Bounds CSR:** `arena_limit[15:0]` defines the exclusive upper word-address bound for all memory accesses.

---

## 2. 32-Bit Instruction Encoding Formats

All instructions are fixed 32-bit words:

```text
 31    28 27    23 22    18 17    13 12              0
+--------+--------+--------+--------+-----------------+
|   op   |   rd   |   rs1  |   rs2  |       imm       |
|  4-bit |  5-bit |  5-bit |  5-bit |     13-bit      |
+--------+--------+--------+--------+-----------------+
```

| Format | Fields Used | Description |
|---|---|---|
| **R-type** | `op`, `rd`, `rs1`, `rs2` | Standard 2-source register ALU/DSP/FP32 (`imm = 0`) |
| **R-ext** | `op=13`, `rd`, `rs1`, `rs2`, `imm[3:0]` | Extended ALU (`OP_ALU_EXT`), sub-op in `imm[3:0]` |
| **I-type (signed)** | `op`, `rd`, `rs1`, `imm[12:0]` | Sign-extended 13-bit immediate (`ADDI`: `-4096..+4095`) |
| **I-type (shift)** | `op=3`, `rd`, `rs1`, `imm[4:0]` | 5-bit immediate rotate left (`ROL`: `0..31`) |
| **U-type (`LUI`)** | `op=14`, `rd`, `imm[12:0]` | Loads upper 13 bits `{imm[12:0], 19'd0}` (`rs1`/`rs2` ignored) |
| **B-imm (`BITI`)** | `op=15`, `rd`, `rs1`, `imm[12:11]`, `imm[10:0]` | 2-bit funct in `imm[12:11]`, 11-bit zero-extended imm (`RORI` uses `imm[4:0]`) |
| **M-type (Load)** | `op=4`, `rd`, `rs1`, `imm[12:0]` | Unsigned 13-bit word offset (`0..8191`) |
| **M-type (Store)** | `op=5`, `rs1`, `rs2`, `imm[12:0]` | Base `rs1`, store data `rs2`, unsigned 13-bit word offset |
| **BR-type** | `op=12`, `rd[2:0]`, `rs1`, `rs2`, `imm[12:0]` | 6-way conditional branch (`rd[2:0]` = condition), signed 13-bit PC-rel offset |

---

## 3. Complete 36-Instruction Table

### 3.1 Base v1.0 Instructions (13 — Unchanged)

| Op | Mnemonic | Format | Dual-Issue Lane 1 | Semantics |
|---:|---|---|:---:|---|
| 0 | `NOP` | — | Yes | No operation |
| 1 | `ADD rd, rs1, rs2` | R | Yes | `rd = rs1 + rs2` |
| 2 | `XOR rd, rs1, rs2` | R | Yes | `rd = rs1 ^ rs2` |
| 3 | `ROL rd, rs1, shamt` | I-shift | Yes | `rd = (rs1 << sh) \| (rs1 >> (32 - sh))` |
| 4 | `LOAD rd, rs1, imm` | M-Load | No | `addr = rs1[15:0] + imm`; bounds check; `rd = mem[addr]` |
| 5 | `STORE rs1, rs2, imm` | M-Store | No | `addr = rs1[15:0] + imm`; bounds check; `mem[addr] = rs2` |
| 6 | `ADDI rd, rs1, imm` | I-signed | Yes | `rd = rs1 + sext13(imm)` |
| 7 | `MUL rd, rs1, rs2` | R | No | 4-cycle balanced partial-product multiply (`ENABLE_DSP_FPU=1`) |
| 8 | `MAC rd, rs1, rs2` | R | No | `rd = (rs1 * rs2) + rd` (4-cycle, `ENABLE_DSP_FPU=1`) |
| 9 | `DIV rd, rs1, rs2` | R | No | 32-cycle non-blocking unsigned divide (div-by-0 divisor coerced to 1) |
| 10 | `FADD rd, rs1, rs2` | R | No | 4-cycle IEEE-754-like FP32 add (`ENABLE_DSP_FPU=1`) |
| 11 | `FMUL rd, rs1, rs2` | R | No | 4-cycle IEEE-754-like FP32 mul (`ENABLE_DSP_FPU=1`) |
| 12 | `BNE rs1, rs2, off` | BR (`rd=0`) | No | Branch if `rs1 != rs2` |

### 3.2 `OP_ALU_EXT = 13` — Extended R-Type ALU (13 New)

Executes in 1 cycle on **both** dual-issue ALU lanes (`Lane 0` and `Lane 1`). Sub-opcode encoded in `imm[3:0]`:

| `imm[3:0]` | Mnemonic | Inspiration | Semantics |
|---:|---|---|---|
| 0 | `SUB rd, rs1, rs2` | RV32I | `rd = rs1 - rs2` |
| 1 | `AND rd, rs1, rs2` | RV32I | `rd = rs1 & rs2` |
| 2 | `OR rd, rs1, rs2` | RV32I | `rd = rs1 \| rs2` |
| 3 | `SLL rd, rs1, rs2` | RV32I | `rd = rs1 << rs2[4:0]` |
| 4 | `SRL rd, rs1, rs2` | RV32I | `rd = rs1 >> rs2[4:0]` (logical) |
| 5 | `SRA rd, rs1, rs2` | RV32I | `rd = $signed(rs1) >>> rs2[4:0]` (arithmetic) |
| 6 | `SLT rd, rs1, rs2` | RV32I | `rd = ($signed(rs1) < $signed(rs2)) ? 1 : 0` |
| 7 | `SLTU rd, rs1, rs2` | RV32I | `rd = (rs1 < rs2) ? 1 : 0` |
| 8 | `ROR rd, rs1, rs2` | Zbb | `rd = (rs1 >> b) \| (rs1 << (32 - b))` (`b = rs2[4:0]`) |
| 9 | `CZERO.EQZ rd, rs1, rs2` | Zicond | `rd = (rs2 == 0) ? 0 : rs1` |
| 10 | `CZERO.NEZ rd, rs1, rs2` | Zicond | `rd = (rs2 != 0) ? 0 : rs1` |
| 11 | `MINU rd, rs1, rs2` | Zbb | `rd = (rs1 < rs2) ? rs1 : rs2` (unsigned) |
| 12 | `MAXU rd, rs1, rs2` | Zbb | `rd = (rs1 > rs2) ? rs1 : rs2` (unsigned) |

*(Reserved `imm[3:0] = 13..15` evaluate to `0`.)*  
*(Assembler accepts underscore aliases `CZERO_EQZ` and `CZERO_NEZ`.)*

### 3.3 `OP_LUI = 14` — Upper Immediate (1 New)

Executes in 1 cycle on **both** dual-issue ALU lanes with zero extra pipeline registers. Does **not** read `rs1` or `rs2`.

| Op | Mnemonic | Semantics |
|---:|---|---|
| 14 | `LUI rd, imm13` | `rd = {imm[12:0], 19'd0}` (`imm13` unsigned `0..8191`, loads bits `[31:19]`) |

### 3.4 `OP_BITI = 15` — Bitwise & Rotate Immediate (4 New)

Executes in 1 cycle on **both** dual-issue ALU lanes. Reads `rs1`, writes `rd`, does **not** read `rs2`.

| `imm[12:11]` | Mnemonic | Immediate Range | Semantics |
|---:|---|---|---|
| `2'b00` | `ANDI rd, rs1, imm11` | `0..2047` (zero-ext) | `rd = rs1 & {21'd0, imm[10:0]}` |
| `2'b01` | `ORI rd, rs1, imm11` | `0..2047` (zero-ext) | `rd = rs1 \| {21'd0, imm[10:0]}` |
| `2'b10` | `XORI rd, rs1, imm11` | `0..2047` (zero-ext) | `rd = rs1 ^ {21'd0, imm[10:0]}` |
| `2'b11` | `RORI rd, rs1, shamt` | `0..31` (`imm[4:0]`) | `rd = (rs1 >> sh) \| (rs1 << (32 - sh))` |

### 3.5 `OP_BNE = 12` — 6-Way Conditional Branch Family (5 New + `BNE`)

Uses the otherwise unused `rd[2:0]` field of `OP_BNE`. When `rd = 0`, behavior is identical to v1.0 `BNE`.

| `rd[2:0]` | Mnemonic | Condition |
|---:|---|---|
| 0 | `BNE rs1, rs2, off` | `rs1 != rs2` |
| 1 | `BEQ rs1, rs2, off` | `rs1 == rs2` |
| 2 | `BLT rs1, rs2, off` | `$signed(rs1) < $signed(rs2)` |
| 3 | `BGE rs1, rs2, off` | `$signed(rs1) >= $signed(rs2)` |
| 4 | `BLTU rs1, rs2, off` | `rs1 < rs2` |
| 5 | `BGEU rs1, rs2, off` | `rs1 >= rs2` |

*(Reserved `rd[2:0] = 6..7` default to `BNE`.)*

---

## 4. Hardware Arena Bounds-Check Semantics

- Every `LOAD` computes `early_addr = rs1[15:0] + {3'd0, imm[12:0]}` in **Stage 1A**.
- Every `STORE` computes `ex_addr0 = s3_a0[15:0] + {3'd0, s3_imm0}` in **Stage 3**.
- If `addr >= arena_limit`, hardware latches `trap_oob = 1'b1`, suppresses the memory operation, and freezes retirement/cycle counters until reset.
- No software-only bounds check bypass is possible across any tier (`fmx_nano`, `fmx_pro`, `fmx_ultra`).

---

## 5. Zbb & Zicond Design Rationale

- **`CZERO.EQZ` / `CZERO.NEZ` (Zicond):** Enables branchless conditional select (`res = cond ? a : b`) in 3 ALU instructions (`CZERO.EQZ t1, a, cond; CZERO.NEZ t2, b, cond; OR res, t1, t2`), eliminating branch misprediction penalties on Ultra and avoiding control-flow divergence.
- **`MINU` / `MAXU` (Zbb):** Single-cycle unsigned clamping and bounds saturation (`arena` offset clamping, ring-buffer watermarks) with zero branch overhead.
- **`ROR` / `RORI` (Zbb):** Pairs with `ROL` to cover symmetric 32-bit bit-rotation kernels (cryptographic hashes, CRC, PRNGs) in 1 cycle.
- **Zero Pipeline Register Cost:** All 23 new instructions reuse the existing Stage 2/3/4 pipeline registers (`s2_op*`, `s3_op*`, `s3_rd*`, `s3_imm*`), preserving critical-path register count across 28nm–130nm synthesis targets.

---

## 6. Fermix Compiler ABI Conventions (Recommended)

Because `r0` is not hardwired to zero, compiler codegen should reserve a dedicated zero/base register by convention:

| Registers | Convention | Notes |
|---|---|---|
| `r0`–`r23` | Caller-saved / general temporaries | Dual-issue ALU targets |
| `r24`–`r29` | Callee-saved / loop & address registers | — |
| `r30` | Stack / frame pointer (optional) | Arena-bounded word offset |
| `r31` | Conventional zero / arena-base register (`0`) | Matches existing `tb/` conventions (`rf[31] == 0` after reset) |

---

## 7. Assembler Quick Start

```bash
# Run built-in 36-instruction bit-exact self-test
python3 tools/fmx_asm.py --self-test

# Assemble .s to .hex
python3 tools/fmx_asm.py program.s -o program.hex

# Disassemble .hex back to .s
python3 tools/fmx_asm.py --disasm program.hex -o program.dis.s
```
