# FMX-DF v2 ISA SSOT Reference Table

Auto-generated from `spec/fmx_isa_v2.json` (`v2026.12.31-isa2.0`). Do not edit manually.

## Custom-0 (`opcode = 0x0B` / `7'b0001011`)

| Instruction | `funct3` | Summary |
|---|---|---|
| `FMX.BCHK` | `3'b000` | Unsigned index check (rs1 >= rs2 traps FMX_BOUNDS); rd = rs1 |
| `FMX.BCHKR` | `3'b001` | Unsigned range check (rs1 > rs2 traps FMX_BOUNDS); rd = rs2 - rs1 |
| `FMX.BCHK_SPAN` | `3'b010` | 33-bit carry-safe span check (rs1 + width > limit traps FMX_BOUNDS) |
| `FMX.EPREV` | `3'b011` | Atomic drain and mepoch_active advance (0 auto-increments skipping 0) |

## Custom-1 (`opcode = 0x2B` / `7'b0101011`)

| Instruction | `funct3` | Summary |
|---|---|---|
| `FMX.MACQ31` | `3'b000` | Signed Q1.31 saturating multiply-accumulate into rd |
| `FMX.QADD32` | `3'b001` | Signed 32-bit saturating add |
| `FMX.QSUB32` | `3'b010` | Signed 32-bit saturating subtract |
| `FMX.DOT4S8` | `3'b011` | 4-lane signed int8 dot product accumulate into rd |

## ALU Opcodes (5-bit)

| Name | Value | Group |
|---|---|---|
| `ALU_ADD` | `0` | RV32I |
| `ALU_SUB` | `1` | RV32I |
| `ALU_SLL` | `2` | RV32I |
| `ALU_SLT` | `3` | RV32I |
| `ALU_SLTU` | `4` | RV32I |
| `ALU_XOR` | `5` | RV32I |
| `ALU_SRL` | `6` | RV32I |
| `ALU_SRA` | `7` | RV32I |
| `ALU_OR` | `8` | RV32I |
| `ALU_AND` | `9` | RV32I |
| `ALU_SH1ADD` | `10` | Zba |
| `ALU_SH2ADD` | `11` | Zba |
| `ALU_SH3ADD` | `12` | Zba |
| `ALU_ANDN` | `13` | Zbb |
| `ALU_ORN` | `14` | Zbb |
| `ALU_XNOR` | `15` | Zbb |
| `ALU_MIN` | `16` | Zbb |
| `ALU_MAX` | `17` | Zbb |
| `ALU_MINU` | `18` | Zbb |
| `ALU_MAXU` | `19` | Zbb |
| `ALU_BSET` | `20` | Zbs |
| `ALU_BCLR` | `21` | Zbs |
| `ALU_BINV` | `22` | Zbs |
| `ALU_BEXT` | `23` | Zbs |
| `ALU_BCHK` | `24` | custom-0 |
| `ALU_BCHKR` | `25` | custom-0 |
| `ALU_BCHK_SPAN` | `26` | custom-0 |

## CSR Addresses (12-bit)

| Name | Address | Description |
|---|---|---|
| `CSR_FFLAGS` | `0x001` | FP exception flags {NV, DZ, OF, UF, NX} |
| `CSR_MSTATUS` | `0x300` | Machine status (MIE[3], MPIE[7], MPP[12:11]) |
| `CSR_MTVEC` | `0x305` | Machine trap vector base and mode |
| `CSR_MEPC` | `0x341` | Machine exception PC (bit 0 hardwired 0) |
| `CSR_MCAUSE` | `0x342` | Machine trap cause code |
| `CSR_MTVAL` | `0x343` | Machine trap value |
| `CSR_MEPOCH_ACTIVE` | `0x7C0` | Active 16-bit epoch (0 forbidden, coerced to 1) |
| `CSR_MTRAP_FMX` | `0x7C1` | FMX trap latch {cause[15:0], epoch[15:0]} |
| `CSR_MCAP_ID` | `0x7C2` | Active Capability Register File ID |
| `CSR_MCYCLE` | `0xB00` | Lower 32 bits of cycle counter |
| `CSR_MINSTRET` | `0xB02` | Lower 32 bits of retired instruction counter |

## Trap Causes (`mcause`)

| Name | Code | Description |
|---|---|---|
| `CAUSE_FMX_BOUNDS` | `0x18` | BCHK/BCHKR/BCHK_SPAN or arena bounds fault |
| `CAUSE_FMX_EPOCH` | `0x19` | Epoch mismatch on memory or Cap-NoC response |
| `CAUSE_FMX_CAP_REVOKED` | `0x1A` | Access targets a revoked capability or epoch |
| `CAUSE_FMX_CAP_PERM` | `0x1B` | Capability permission or Zcmp fault |

## Cap-NoC Status Codes

| Name | Code | Description |
|---|---|---|
| `NOC_STATUS_OK` | `0` | Transaction succeeded |
| `NOC_STATUS_ERR_CAP_INVALID` | `1` | Invalid or unallocated capability ID |
| `NOC_STATUS_ERR_CAP_EPOCH` | `2` | Capability epoch mismatch |
| `NOC_STATUS_ERR_CAP_BOUNDS` | `3` | Address or burst exceeds capability bounds |
| `NOC_STATUS_ERR_CAP_PERM` | `4` | Capability RWX or owner permission denied |
| `NOC_STATUS_ERR_UNMAPPED` | `5` | Address does not match any slave window |
| `NOC_STATUS_ERR_SLAVE` | `6` | Target slave returned bus error |
| `NOC_STATUS_ERR_CAP_SCRUB` | `7` | Capability locked pending epoch-wrap scrub |

## SoC v2 Memory Map

| Region | Range (Inclusive) | Description |
|---|---|---|
| `S0` | `0x00000000..0x000FFFFF` | On-chip SRAM window (1 MB slot / 256 KB SRAM) |
| `S1_OPI` | `0x10000000..0x1FFFFFFF` | External OPI PSRAM window (256 MB) |
| `S1_QSPI` | `0x20000000..0x2FFFFFFF` | External QSPI Flash XIP window (256 MB) |
| `S2_PERIPH` | `0x40000000..0x400FFFFF` | Peripherals and CSR window (1 MB) |
| `S3_ACCEL` | `0x50000000..0x500FFFFF` | Accelerators window (GPU 0x50000000, BB 0x50080000) |
