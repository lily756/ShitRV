/* Flash XIP Benchmark Linker Script:
 * Trampoline at 0x80000000 jumps immediately to 0x20000000 (SPI Flash XIP),
 * so ALL benchmark instructions execute out of SPI Flash with realistic XIP latency! */
ENTRY(_start)
MEMORY {
    BOOT (rx)  : ORIGIN = 0x80000000, LENGTH = 4K
    FLASH (rx) : ORIGIN = 0x20000000, LENGTH = 256K
    RAM (rw)   : ORIGIN = 0x80010000, LENGTH = 512K
}
SECTIONS {
    .text.init : {
        *(.text.init)
    } > BOOT
    .text : {
        *(.text*)
        *(.rodata*)
    } > FLASH
    . = ALIGN(4);
    _data_lma = LOADADDR(.data);
    .data : AT(ORIGIN(FLASH) + SIZEOF(.text)) {
        _data_start = .;
        *(.data*)
        *(.sdata*)
        . = ALIGN(4);
        _data_end = .;
    } > RAM
    .tohost ALIGN(64) : {
        *(.tohost)
    } > RAM
    /DISCARD/ : { *(.eh_frame*) *(.comment*) *(.riscv.attributes*) }
    .bss (NOLOAD) : {
        _bss_start = .;
        *(.bss*)
        *(.sbss*)
        *(COMMON)
        . = ALIGN(16);
        _bss_end = .;
    } > RAM
    _stack_top = ORIGIN(RAM) + LENGTH(RAM) - 16;
}
