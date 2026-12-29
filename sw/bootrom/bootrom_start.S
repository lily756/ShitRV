/* ZEP-RV32 4 KB BSRAM BootROM Entry (0x0000_0000) */
    .section .text.init, "ax"
    .globl _start
_start:
    /* Set stack at top of safe scratch area in internal 8 MB PSRAM (0x8079_FFC0) */
    li   sp, 0x8079FFC0
    /* Set mtvec to simple trap loop */
    la   t0, _trap_spin
    csrw mtvec, t0
    /* Jump to C main */
    call bootrom_main
_trap_spin:
    j    _trap_spin
