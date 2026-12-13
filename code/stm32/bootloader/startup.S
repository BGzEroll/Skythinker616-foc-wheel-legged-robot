.syntax unified
.cpu cortex-m3
.thumb

.section .isr_vector, "a", %progbits
.word __stack_top
.word Reset_Handler
.rept 5
    .word Default_Handler
.endr
.word 0
.word BOOT_VERSION
/* 引导全程轮询，仅保留 16 个内核向量。 */
.rept 7
    .word Default_Handler
.endr

.section .text.Reset_Handler, "ax", %progbits
.global Reset_Handler
.type Reset_Handler, %function
.thumb_func
Reset_Handler:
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
    b .
.size Default_Handler, . - Default_Handler

.section .text.iap_jump, "ax", %progbits
.global iap_jump
.type iap_jump, %function
.thumb_func
iap_jump:
    msr msp, r0
    bx r1
.size iap_jump, . - iap_jump

.section .note.GNU-stack, "", %progbits
