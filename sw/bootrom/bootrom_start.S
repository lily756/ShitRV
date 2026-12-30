/* ZEP-RV32 4 KB BSRAM BootROM Entry (0x0000_0000) */
    .section .text.init, "ax"
    .globl _start
_start:
    /* Zero-RAM early UART0 heartbeat: emit 'Z' immediately to prove CPU + BootROM + 36MHz + UART0 alive */
    li   t1, 0x10000000
    li   t2, 'Z'
    sw   t2, 0(t1)
    /* Poll SYS_BOOT[1] (psram_init_calib) in pure registers BEFORE touching PSRAM stack */
    li   t3, 0x10001004
1:  lw   t2, 0(t3)
    andi t2, t2, 2
    beqz t2, 1b
    /* PSRAM calibrated! Emit 'P' then enter C BootROM with stack in internal 8 MB PSRAM */
    li   t2, 'P'
    sw   t2, 0(t1)
    li   sp, 0x8079FFC0
    la   t0, _trap_spin
    csrw mtvec, t0
    call bootrom_main
_trap_spin:
    j    _trap_spin
