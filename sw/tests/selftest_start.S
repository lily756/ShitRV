/* ZEP-RV32 Full-SoC Self-Test Entry (XIP @ Flash 0x2000_0000) */
    .section .text.init, "ax"
    .globl _start
_start:
    li   sp, 0x8079E000
    la   t0, _trap_loop
    csrw mtvec, t0
    call selftest_main
_trap_loop:
    j    _trap_loop
