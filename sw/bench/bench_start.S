/* Bare-metal RV32IMAC startup for ZEP-RV32 DSE benchmarks (RAM & Flash XIP) */
    .section .text.init, "ax"
    .globl _start
_start:
    la   sp, _stack_top
    /* Zero BSS */
    la   t0, _bss_start
    la   t1, _bss_end
1:
    bgeu t0, t1, 2f
    sw   zero, 0(t0)
    addi t0, t0, 4
    j    1b
2:
    /* Copy .data if LMA != VMA (Flash XIP mode) */
    la   t0, _data_lma
    la   t1, _data_start
    la   t2, _data_end
    beq  t0, t1, 4f
3:
    bgeu t1, t2, 4f
    lw   t3, 0(t0)
    sw   t3, 0(t1)
    addi t0, t0, 4
    addi t1, t1, 4
    j    3b
4:
    call main
    /* Signal HTIF tohost: a0==0 -> pass (1), else fail ((a0<<1)|1) */
    beqz a0, 5f
    slli a0, a0, 1
    ori  a0, a0, 1
    j    6f
5:
    li   a0, 1
6:
    la   t0, tohost
    sw   a0, 0(t0)
    fence
7:
    j    7b

    .section .tohost, "aw"
    .align 6
    .globl tohost
tohost:
    .word 0
    .word 0
