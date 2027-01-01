    .section .text.start, "ax"
    .global _start
_start:
    la      sp, _stack_top
    call    fmx_bench_main
    /* Write return checksum to TOHOST (0x0000FFF0) to signal completion */
    li      t0, 0x0000FFF0
    sw      a0, 0(t0)
1:
    j       1b
