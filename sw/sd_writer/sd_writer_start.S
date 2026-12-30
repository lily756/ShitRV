/* ZEP-RV32 RAM-Resident TF Card Flasher Entry (0x8000_0000) */
    .section .text.init, "ax"
    .globl _start
_start:
    li   sp, 0x8079FFC0
    la   t0, __bss_start
    la   t1, __bss_end
1:  bgeu t0, t1, 2f
    sw   zero, 0(t0)
    addi t0, t0, 4
    j    1b
2:  la   t0, _trap_spin
    csrw mtvec, t0
    call sd_writer_main
_trap_spin:
    j    _trap_spin
