// FMX-DF Benchmark: fir_dsp_fp32.s
// Target tiers: Pro / Ultra (requires ENABLE_DSP_FPU=1)
// Description : 8-tap FIR filter kernel running BOTH integer fixed-point
//               (4-cyc MUL/MAC) and IEEE-754 FP32 (4-cyc FMUL/FADD) datapaths
//               over Arena-bounded sample window [0..7] and coefficients [16..23].
//               Writes filtered outputs into Arena [64..67].
// Register map:
//   r31     : Arena base pointer (0 after reset)
//   r0      : Integer MAC accumulator
//   r1      : FP32 FADD accumulator
//   r2..r9  : Loaded input samples x[n-k]
//   r10..r17: Loaded filter coefficients h[k]
//   r18..r25: Intermediate products (integer / FP32)
//   r26     : Output mix/check register
//   r27     : Output frame counter
//   r28     : Frame limit (4)

init:
    ADDI r0, r31, 0           // int_acc = 0
    ADDI r1, r31, 0           // fp_acc  = 0.0
    ADDI r27, r31, 0          // frame = 0
    ADDI r28, r31, 4          // 4 output samples

// Load 8 filter coefficients h[0..7] from Arena [16..23]
load_coeffs:
    LOAD r10, r31, 16
    LOAD r11, r31, 17
    LOAD r12, r31, 18
    LOAD r13, r31, 19
    LOAD r14, r31, 20
    LOAD r15, r31, 21
    LOAD r16, r31, 22
    LOAD r17, r31, 23

fir_loop:
    // Load 8 input samples x[0..7] from Arena [0..7]
    LOAD r2, r31, 0
    LOAD r3, r31, 1
    LOAD r4, r31, 2
    LOAD r5, r31, 3
    LOAD r6, r31, 4
    LOAD r7, r31, 5
    LOAD r8, r31, 6
    LOAD r9, r31, 7

    // Integer fixed-point 8-tap FIR using MUL + MAC
    MUL  r18, r2, r10         // tap 0
    FMUL r19, r2, r10         // tap 0 (FP32)
    MAC  r0, r3, r11          // tap 1 int
    FMUL r20, r3, r11         // tap 1 fp
    MAC  r0, r4, r12          // tap 2 int
    FMUL r21, r4, r12         // tap 2 fp
    MAC  r0, r5, r13          // tap 3 int
    FMUL r22, r5, r13         // tap 3 fp
    ADD  r0, r0, r18          // fold tap 0 into int_acc

    MAC  r0, r6, r14          // tap 4 int
    FMUL r23, r6, r14         // tap 4 fp
    MAC  r0, r7, r15          // tap 5 int
    FMUL r24, r7, r15         // tap 5 fp
    MAC  r0, r8, r16          // tap 6 int
    FMUL r25, r8, r16         // tap 6 fp
    MAC  r0, r9, r17          // tap 7 int

    // FP32 reduction tree (FADD 4-cyc balanced adder)
    FADD r1, r19, r20         // (t0 + t1)
    FADD r26, r21, r22        // (t2 + t3)
    FADD r1, r1, r26          // (t0..t3)
    FADD r26, r23, r24        // (t4 + t5)
    FADD r1, r1, r26          // (t0..t5)
    FADD r1, r1, r25          // (t0..t6)
    FMUL r25, r9, r17         // tap 7 fp
    FADD r1, r1, r25          // (t0..t7)

    // Store filtered integer & FP32 outputs to Arena [64..67]
    STORE r31, r0, 64
    STORE r31, r1, 65
    XOR   r26, r0, r1
    STORE r31, r26, 66

    // Advance frame counter
    ADDI r27, r27, 1
    BNE  r27, r28, fir_loop

done:
    STORE r31, r0, 67
    NOP
