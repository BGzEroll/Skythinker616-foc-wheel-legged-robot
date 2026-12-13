ENTRY(Reset_Handler)

MEMORY
{
    APP (rx) : ORIGIN = 0x08000800, LENGTH = 28K - 8
    RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 10K - 8
}

__app_start = ORIGIN(APP);
__stack_top = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
    .text :
    {
        KEEP(*(.isr_vector))
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > APP

    .data :
    {
        __data_start = .;
        *(.data*)
        . = ALIGN(4);
        __data_end = .;
    } > RAM AT> APP
    __data_load = LOADADDR(.data);

    .bss (NOLOAD) :
    {
        __bss_start = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > RAM
}
