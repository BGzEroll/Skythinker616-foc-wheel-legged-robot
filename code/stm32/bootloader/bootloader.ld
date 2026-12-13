ENTRY(Reset_Handler)
__app_start = 0x08000800;
__app_end = 0x080077F8;

MEMORY
{
    IMAGE (rx) : ORIGIN = 0x08000000, LENGTH = 2K
    RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 10K - 8
}

__stack_top = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
    .text :
    {
        KEEP(*(.isr_vector))
        *(.text*)
        *(.rodata*)
    } > IMAGE

    .data : { *(.data*) } > RAM AT> IMAGE
    ASSERT(SIZEOF(.data) == 0, "Bootloader requires zero-initialized RAM")

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        __bss_start = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > RAM
}
