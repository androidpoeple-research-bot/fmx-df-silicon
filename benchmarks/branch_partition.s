// FMX-DF Benchmark: branch_partition.s
// Target tiers: Ultra (stresses 16-entry 2-bit BHT & S3 branch_flush recovery)
// Description : Branch-heavy array partition & scan loop over Arena [0..31].
//               Mixes taken/not-taken BNE checks, alternating predicate bits,
//               and loop back-edges to stress BHT saturation and misprediction
//               recovery without causing out-of-bounds traps.
// Register map:
//   r31 : Arena base pointer (0 after reset)
//   r0  : Current scan index i
//   r1  : Loop limit N (16)
//   r2  : Left partition write counter
//   r3  : Right partition write counter
//   r4  : Loaded element x
//   r5  : Loaded neighbor y
//   r6  : Mix/hash temp
//   r7  : Alternate flag (toggles 0/1)
//   r8  : Constant 0 reference
//   r9  : Constant 1 reference
//   r10 : Partition checksum left
//   r11 : Partition checksum right

init:
    ADDI r0, r31, 0           // i = 0
    ADDI r1, r31, 16          // N = 16 iterations
    ADDI r2, r31, 0           // left_cnt = 0
    ADDI r3, r31, 0           // right_cnt = 0
    ADDI r7, r31, 0           // toggle = 0
    ADDI r8, r31, 0           // const 0
    ADDI r9, r31, 1           // const 1
    ADDI r10, r31, 17         // left_sum seed
    ADDI r11, r31, 31         // right_sum seed

scan_loop:
    // Load pair of elements from Arena
    LOAD r4, r31, 0
    ADDI r6, r0, 5
    LOAD r5, r31, 1
    ROL  r6, r6, 3

    // Branch 1: alternating predicate (maximizes BHT flip stress)
    BNE  r7, r8, branch_alt
    ADDI r2, r2, 1
    ADD  r10, r10, r4
    XOR  r10, r10, r6
    STORE r31, r10, 64

branch_alt:
    ADDI r3, r3, 1
    ADD  r11, r11, r5
    ROL  r11, r11, 7
    STORE r31, r11, 65

    // Branch 2: data-dependent comparison against r31 (non-zero -> taken)
    BNE  r4, r31, branch_data
    ADDI r10, r10, 13
    XOR  r10, r10, r5

branch_data:
    // Branch 3: secondary parity check
    BNE  r7, r9, branch_even
    ADDI r7, r8, 0            // toggle 1 -> 0
    MUL  r6, r4, r5
    ADD  r11, r11, r6

branch_even:
    ADDI r7, r7, 1            // toggle 0 -> 1

    // Branch 4: loop-invariant comparison (predictable taken)
    BNE  r1, r8, branch_inv
    NOP

branch_inv:
    // Advance scan counter and loop back
    ADDI r0, r0, 1
    BNE  r0, r1, scan_loop

done:
    ADD  r6, r10, r11
    XOR  r6, r6, r2
    ADD  r6, r6, r3
    STORE r31, r2, 66
    STORE r31, r3, 67
    STORE r31, r6, 68
    NOP
