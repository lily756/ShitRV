ENTRY(_start)
MEMORY {
    RAM (rwx) : ORIGIN = 0x80000000, LENGTH = 1M
}
SECTIONS {
    .text : {
        *(.text.init)
        *(.text*)
        *(.rodata*)
    } > RAM
    . = ALIGN(4);
    _data_lma = .;
    .data : {
        _data_start = .;
        *(.data*)
        *(.sdata*)
        . = ALIGN(4);
        _data_end = .;
    } > RAM
    .tohost ALIGN(64) : {
        *(.tohost)
    } > RAM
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
