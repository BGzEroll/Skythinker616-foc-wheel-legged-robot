#pragma once
#include "stm32f103x6.h"

static inline void drive_off(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    (void)RCC->APB2ENR;
    GPIOA->BRR = GPIO_BRR_BR3;
    GPIOA->CRL = (GPIOA->CRL & ~(GPIO_CRL_CNF3 | GPIO_CRL_MODE3)) | GPIO_CRL_MODE3_1;
}

/* HSI / 2 × 16，APB1 32 MHz。旧引导跳转时 PLL 已运行。 */
static inline void clock_init(void)
{
    if ((RCC->CFGR & RCC_CFGR_SWS) == RCC_CFGR_SWS_PLL) return;
    FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2;
    RCC->CFGR = RCC_CFGR_PLLMULL16 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_ADCPRE_DIV6;
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {}
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}
}
