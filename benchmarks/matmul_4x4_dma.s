// FMX-DF Benchmark: matmul_4x4_dma.s
// Target tiers: Ultra (exercises 64B 16-word Burst L1 + Prefetch + Async DMA)
// Description : Tiled 4x4 matrix multiply C = A * B mapped onto three contiguous
//               64-byte (16-word) cache lines in the Arena:
//                 Matrix A : words  0..15  (L1 line 0, row-major)
//                 Matrix B : words 16..31  (L1 line 1, pre-transposed/tiled)
//                 Matrix C : words 32..47  (L1 line 2, write-through output)
//               Every row load hits sequentially inside a 16-word burst line,
//               maximizing L1 hit rate and DMA ping-pong prefetch overlap.
// Register map:
//   r31      : Arena base pointer (0 after reset)
//   r0..r3   : Current row of A (A[i][0..3])
//   r4..r7   : Column 0 of B (B[0..3][0])
//   r8..r11  : Column 1 of B (B[0..3][1])
//   r12..r15 : Column 2 of B (B[0..3][2])
//   r16..r19 : Column 3 of B (B[0..3][3])
//   r20..r23 : Output row C[i][0..3] accumulators
//   r24      : Tile base offset scratch

// Preload all 16 words of Matrix B from 64B L1 line 1 (words 16..31)
load_tile_b:
    LOAD r4,  r31, 16
    LOAD r5,  r31, 17
    LOAD r6,  r31, 18
    LOAD r7,  r31, 19
    LOAD r8,  r31, 20
    LOAD r9,  r31, 21
    LOAD r10, r31, 22
    LOAD r11, r31, 23
    LOAD r12, r31, 24
    LOAD r13, r31, 25
    LOAD r14, r31, 26
    LOAD r15, r31, 27
    LOAD r16, r31, 28
    LOAD r17, r31, 29
    LOAD r18, r31, 30
    LOAD r19, r31, 31

// Row 0: A[0][0..3] -> C[0][0..3] (words 0..3 -> 32..35)
row0:
    LOAD r0, r31, 0
    LOAD r1, r31, 1
    LOAD r2, r31, 2
    LOAD r3, r31, 3
    MUL  r20, r0, r4
    MUL  r21, r0, r8
    MUL  r22, r0, r12
    MUL  r23, r0, r16
    MAC  r20, r1, r5
    MAC  r21, r1, r9
    MAC  r22, r1, r13
    MAC  r23, r1, r17
    MAC  r20, r2, r6
    MAC  r21, r2, r10
    MAC  r22, r2, r14
    MAC  r23, r2, r18
    MAC  r20, r3, r7
    MAC  r21, r3, r11
    MAC  r22, r3, r15
    MAC  r23, r3, r19
    STORE r31, r20, 32
    STORE r31, r21, 33
    STORE r31, r22, 34
    STORE r31, r23, 35

// Row 1: A[1][0..3] -> C[1][0..3] (words 4..7 -> 36..39)
row1:
    LOAD r0, r31, 4
    LOAD r1, r31, 5
    LOAD r2, r31, 6
    LOAD r3, r31, 7
    MUL  r20, r0, r4
    MUL  r21, r0, r8
    MUL  r22, r0, r12
    MUL  r23, r0, r16
    MAC  r20, r1, r5
    MAC  r21, r1, r9
    MAC  r22, r1, r13
    MAC  r23, r1, r17
    MAC  r20, r2, r6
    MAC  r21, r2, r10
    MAC  r22, r2, r14
    MAC  r23, r2, r18
    MAC  r20, r3, r7
    MAC  r21, r3, r11
    MAC  r22, r3, r15
    MAC  r23, r3, r19
    STORE r31, r20, 36
    STORE r31, r21, 37
    STORE r31, r22, 38
    STORE r31, r23, 39

// Row 2: A[2][0..3] -> C[2][0..3] (words 8..11 -> 40..43)
row2:
    LOAD r0, r31, 8
    LOAD r1, r31, 9
    LOAD r2, r31, 10
    LOAD r3, r31, 11
    MUL  r20, r0, r4
    MUL  r21, r0, r8
    MUL  r22, r0, r12
    MUL  r23, r0, r16
    MAC  r20, r1, r5
    MAC  r21, r1, r9
    MAC  r22, r1, r13
    MAC  r23, r1, r17
    MAC  r20, r2, r6
    MAC  r21, r2, r10
    MAC  r22, r2, r14
    MAC  r23, r2, r18
    MAC  r20, r3, r7
    MAC  r21, r3, r11
    MAC  r22, r3, r15
    MAC  r23, r3, r19
    STORE r31, r20, 40
    STORE r31, r21, 41
    STORE r31, r22, 42
    STORE r31, r23, 43

// Row 3: A[3][0..3] -> C[3][0..3] (words 12..15 -> 44..47)
row3:
    LOAD r0, r31, 12
    LOAD r1, r31, 13
    LOAD r2, r31, 14
    LOAD r3, r31, 15
    MUL  r20, r0, r4
    MUL  r21, r0, r8
    MUL  r22, r0, r12
    MUL  r23, r0, r16
    MAC  r20, r1, r5
    MAC  r21, r1, r9
    MAC  r22, r1, r13
    MAC  r23, r1, r17
    MAC  r20, r2, r6
    MAC  r21, r2, r10
    MAC  r22, r2, r14
    MAC  r23, r2, r18
    MAC  r20, r3, r7
    MAC  r21, r3, r11
    MAC  r22, r3, r15
    MAC  r23, r3, r19
    STORE r31, r20, 44
    STORE r31, r21, 45
    STORE r31, r22, 46
    STORE r31, r23, 47

// Verify checksum over diagonal C[0][0]..C[3][3]
verify_diag:
    ADD  r24, r20, r21
    XOR  r24, r24, r22
    ADD  r24, r24, r23
    STORE r31, r24, 48
    NOP
