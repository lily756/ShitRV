/* Linker script for ZEP-RV32 4 KB BSRAM BootROM (0x0000_0000..0x0000_0FFF) */
OUTPUT_ARCH(riscv)
ENTRY(_start)

MEMORY {
    ROM (rx)  : ORIGIN = 0x00000000, LENGTH = 2K
    RAM (rwx) : ORIGIN = 0x8079E000, LENGTH = 8K
}

SECTIONS {
    .text : {
        *(.text.init)
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > ROM

    .bss (NOLOAD) : {
        *(.bss*)
        *(.sbss*)
        *(COMMON)
    } > RAM

    /DISCARD/ : {
        *(.note*)
        *(.eh_frame*)
        *(.comment*)
        *(.riscv.attributes*)
    }
}
