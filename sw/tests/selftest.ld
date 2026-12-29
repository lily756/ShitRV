/* Linker script for XIP bare-metal self-test @ Flash 0x2000_0000 */
OUTPUT_ARCH(riscv)
ENTRY(_start)

MEMORY {
    FLASH (rx)  : ORIGIN = 0x20000000, LENGTH = 64K
    RAM   (rwx) : ORIGIN = 0x80780000, LENGTH = 120K
}

SECTIONS {
    .text : {
        *(.text.init)
        *(.text .text.*)
        *(.rodata .rodata.*)
    } > FLASH

    .data : {
        *(.data .data.*)
    } > RAM AT > FLASH

    .bss : {
        *(.bss .bss.*)
        *(COMMON)
    } > RAM
}
