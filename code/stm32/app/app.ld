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

    /* 裸机启动只复制 data 和清零 bss，全局对象必须静态初始化。 */
    .constructors :
    {
        KEEP(*(.preinit_array* .init_array* .fini_array* .ctors* .dtors*))
    } > APP
    ASSERT(SIZEOF(.constructors) == 0, "dynamic initialization is unsupported")

    .data :
    {
        __data_start = .;
        *(.ramfunc)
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
    ASSERT(__stack_top - __bss_end >= 2048, "insufficient interrupt stack")
}
