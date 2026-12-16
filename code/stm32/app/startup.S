.syntax unified
.cpu cortex-m3
.thumb

.section .isr_vector, "a", %progbits
.word __stack_top
.word Reset_Handler
.rept 5
    .word Default_Handler
.endr
.word 0x324c4857  /* WHL2 */
.word APP_VERSION
/* 前 9 个向量含镜像标记和版本。 */
.rept 7+17
    .word Default_Handler
.endr
.word DMA1_Channel7_IRQHandler
.rept 2
    .word Default_Handler
.endr
.word USB_LP_CAN1_RX0_IRQHandler
.word Default_Handler
.word CAN1_SCE_IRQHandler
.rept 5
    .word Default_Handler
.endr
.word TIM2_IRQHandler
.rept 2
    .word Default_Handler
.endr
.word I2C1_EV_IRQHandler
.word I2C1_ER_IRQHandler
.rept 10
    .word Default_Handler
.endr

.section .text.Reset_Handler, "ax", %progbits
.global Reset_Handler
.type Reset_Handler, %function
.thumb_func
Reset_Handler:
    ldr r0, =0xe000ed08
    ldr r1, =__app_start
    str r1, [r0]
    dsb
    isb
    ldr r0, =__data_load
    ldr r1, =__data_start
    ldr r2, =__data_end
0:
    cmp r1, r2
    bhs 3f
    ldr r3, [r0], #4
    str r3, [r1], #4
    b 0b
3:
    ldr r0, =__bss_start
    ldr r1, =__bss_end
    movs r2, #0
1:
    cmp r0, r1
    bhs 2f
    str r2, [r0], #4
    b 1b
2:
    b firmware_main
.size Reset_Handler, . - Reset_Handler

.section .text.Default_Handler, "ax", %progbits
.type Default_Handler, %function
.thumb_func
Default_Handler:
    /* 包括 HardFault 和 NMI，直接拉低 PA3，不依赖栈和 C 运行环境。 */
    cpsid i
    ldr r0, =0x40010814
    movs r1, #8
    str r1, [r0]
    dsb
    b .
.size Default_Handler, . - Default_Handler

.section .note.GNU-stack, "", %progbits
