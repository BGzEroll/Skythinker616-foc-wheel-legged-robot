ENTRY(Reset_Handler)
image_magic = DEFINED(APP_BUILD) ? 0x324c4857 : 0;
image_version = DEFINED(APP_BUILD) ? VERSION_CODE : 0;

__app_start = 0x08000800;
__app_end = 0x080077F8;
__image_start = DEFINED(APP_BUILD) ? __app_start : 0x08000000;
__image_end = DEFINED(APP_BUILD) ? __app_end : __app_start;

MEMORY
{
    IMAGE (rx) : ORIGIN = __image_start, LENGTH = __image_end - __image_start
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
