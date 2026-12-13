#include "board.h"
#include "boot_interface.h"
#include "can.h"
#include "flash.h"

extern const uint8_t __app_start[];
void iap_jump(uint32_t stack, uint32_t entry) __attribute__((noreturn));

static void start_app(void)
{
    SysTick->CTRL = 0;
    SysTick->VAL = 0;
    can_release();
    /* HSI 一直开启，切回 8 MHz 后关 PLL。PA3/PA4 保持关闭。 */
    RCC->CFGR = 0;
    while (RCC->CFGR & RCC_CFGR_SWS) {}
    RCC->CR &= ~RCC_CR_PLLON;
    while (RCC->CR & RCC_CR_PLLRDY) {}
    FLASH->ACR = 0;
    SCB->VTOR = (uintptr_t)__app_start;
    __DSB();
    __ISB();
    const uint32_t *vectors = (const uint32_t *)__app_start;
    iap_jump(vectors[0], vectors[1]);
}

void firmware_main(void)
{
    drive_off();
    bool stay_in_boot = (RCC->CSR & RCC_CSR_SFTRSTF) && IAP_BOOT_FLAG == IAP_BOOT_MAGIC;
#ifdef ORIGINAL_BOARD
    GPIOA->BSRR = GPIO_BSRR_BS3;
    GPIOA->CRL = (GPIOA->CRL & ~(GPIO_CRL_CNF3 | GPIO_CRL_MODE3)) | GPIO_CRL_CNF3_1;
    if (!(GPIOA->IDR & GPIO_IDR_IDR3)) stay_in_boot = true;
#endif
    RCC->CSR |= RCC_CSR_RMVF;
    IAP_BOOT_FLAG = 0;
    clock_init();
    SysTick->LOAD = 2400000 - 1;  /* 64 MHz / 8，300 ms */
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_ENABLE_Msk;
    bool ready = false;
    for (;;) {
        if (!stay_in_boot && (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk)) {
            if (app_valid()) start_app();
            stay_in_boot = true;
        }
        if (!ready) ready = can_init();
        else can_poll(&stay_in_boot);
    }
}
