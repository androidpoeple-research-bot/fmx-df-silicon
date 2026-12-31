// FMX-DF Benchmark: crc32_stream.s
// Target tiers: Nano / Pro / Ultra
// Description : Bit-manipulation & ROL cyclic-rotate streaming checksum over
//               a 16-word Arena-bounded input buffer (words 0..15), storing
//               per-lane folds and final mixed checksum into words 60..64.
// Register map:
//   r31 : Arena base pointer (0 after reset)
//   r0  : Primary CRC/mixing state
//   r1  : Secondary lane mixing state
//   r2  : Tertiary avalanche accumulator
//   r3  : Byte/word rotate temp
//   r4..r7 : Dual-issue scratch temps
//   r8  : Loop counter / word index (0..15)
//   r9  : Loop bound (16)
//   r10 : Seed constant / mask mix
//   r16..r23 : Loaded input words (bank A/B)

init:
    ADDI r0, r31, 1365        // initial CRC seed lane 0
    ADDI r1, r31, 2730        // initial CRC seed lane 1
    ADDI r2, r31, 4095        // avalanche accumulator seed
    ADDI r8, r31, 0           // i = 0
    ADDI r9, r31, 16          // N = 16 words (64B Arena line 0)
    ADDI r10, r31, 193        // prime mixing tweak

// Unrolled 4-word chunked stream body (4 iterations x 4 words = 16 words)
// Demonstrates dual-issue ALU + ROL pairing with S1 Early AGU bounds checks.
stream_loop:
    // Load 4 contiguous Arena words (0..3 relative to chunk offset)
    LOAD r16, r31, 0
    ADDI r3, r0, 7
    LOAD r17, r31, 1
    ADDI r4, r1, 13
    LOAD r18, r31, 2
    ROL  r5, r3, 7
    LOAD r19, r31, 3
    ROL  r6, r4, 13

    // Round 0: fold word 0 into lane 0 with dual ROL/XOR/ADD
    XOR  r0, r0, r16
    ROL  r7, r1, 5
    ROL  r0, r0, 11
    ADD  r2, r2, r5
    XOR  r0, r0, r10
    ADD  r1, r1, r6

    // Round 1: fold word 1 into lane 1
    XOR  r1, r1, r17
    ROL  r3, r0, 3
    ROL  r1, r1, 17
    ADD  r2, r2, r7
    XOR  r1, r1, r3
    ADD  r0, r0, r17

    // Round 2: fold word 2 into both lanes
    XOR  r0, r0, r18
    ROL  r4, r1, 9
    ROL  r0, r0, 13
    ADD  r2, r2, r18
    XOR  r0, r0, r4
    ADDI r10, r10, 37

    // Round 3: fold word 3 + cross-lane avalanche
    XOR  r1, r1, r19
    ROL  r5, r0, 19
    ROL  r1, r1, 7
    ADD  r2, r2, r19
    XOR  r2, r2, r5
    ADD  r0, r0, r1

    // Persist intermediate state into Arena scratch (within bounds)
    STORE r31, r0, 60
    STORE r31, r1, 61

    // Advance stream counter and loop
    ADDI r8, r8, 4
    ADDI r10, r10, 11
    BNE  r8, r9, stream_loop

// Finalize CRC avalanche fold and commit within Arena bounds (62..64)
finalize:
    ROL  r3, r0, 15
    ROL  r4, r1, 23
    XOR  r5, r3, r4
    ADD  r6, r5, r2
    ROL  r7, r6, 11
    XOR  r0, r6, r7
    STORE r31, r0, 62
    STORE r31, r2, 63
    STORE r31, r6, 64
    NOP
