#pragma once
#include <stdbool.h>
#include "iap.h"

static inline void board_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    (void)RCC->APB2ENR;
#ifdef ORIGINAL_BOARD
    GPIOA->BSRR = GPIO_BSRR_BR4 | GPIO_BSRR_BS3;
    GPIOA->CRL = (GPIOA->CRL & ~(GPIO_CRL_CNF4 | GPIO_CRL_MODE4 |
                                GPIO_CRL_CNF3 | GPIO_CRL_MODE3)) |
                 GPIO_CRL_MODE4_1 | GPIO_CRL_CNF3_1;
#else
    /* 管理修改版的 PA3 直接控制 DRV8313 三路使能。 */
    GPIOA->BRR = GPIO_BRR_BR3;
    GPIOA->CRL = (GPIOA->CRL & ~(GPIO_CRL_CNF3 | GPIO_CRL_MODE3)) |
                 GPIO_CRL_MODE3_1;
#endif
}

static inline bool button_pressed(void)
{
#ifdef ORIGINAL_BOARD
    return !(GPIOA->IDR & GPIO_IDR_IDR3);
#else
    return false;
#endif
}

static uint32_t address;

static void can_init(void)
{
    /* HSI / 2 * 16 = 64 MHz; APB1 = 32 MHz. */
    if ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
        FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2;
        RCC->CFGR = RCC_CFGR_PLLMULL16 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_ADCPRE_DIV6;
        RCC->CR |= RCC_CR_PLLON;
        while (!(RCC->CR & RCC_CR_PLLRDY)) {}
        RCC->CFGR |= RCC_CFGR_SW_PLL;
        while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}
    }

    /* PA11 is floating input, PA12 is alternate-function push-pull. */
    GPIOA->CRH = (GPIOA->CRH & ~(GPIO_CRH_CNF12 | GPIO_CRH_MODE12)) |
                 GPIO_CRH_CNF12_1 | GPIO_CRH_MODE12;
    RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;
    (void)RCC->APB1ENR;
    CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_ABOM;
    while (!(CAN1->MSR & CAN_MSR_INAK)) {}
    /* Prescaler 2, BS1 11 tq, BS2 4 tq, SJW 1 tq. */
    CAN1->BTR = (10u << CAN_BTR_TS1_Pos) | (3u << CAN_BTR_TS2_Pos) | 1u;

    address = device_address((const void *)UID_BASE);
    CAN1->FMR |= CAN_FMR_FINIT;
    CAN1->FS1R = 7;
    CAN1->sFilterRegister[0].FR1 = (address << 3) | CAN_RI0R_IDE;
    CAN1->sFilterRegister[0].FR2 = (BROADCAST << 3) | CAN_RI0R_IDE | CAN_RI0R_RTR;
    CAN1->sFilterRegister[1].FR1 = (CAN_EXT(DISCOVER, BROADCAST) << 3) | CAN_RI0R_IDE;
    CAN1->sFilterRegister[1].FR2 = 0xfffffffe;
    CAN1->FA1R = 3;
#ifdef APP_VERSION
    /* 只接收两组电压帧及全局停止。 */
    CAN1->sFilterRegister[2].FR1 = CONTROL_A << 21;
    CAN1->sFilterRegister[2].FR2 = (0x7feu << 21) | CAN_RI0R_IDE | CAN_RI0R_RTR;
    CAN1->sFilterRegister[3].FR1 = 0;
    CAN1->sFilterRegister[3].FR2 = (0x7ffu << 21) | CAN_RI0R_IDE | CAN_RI0R_RTR;
    CAN1->FS1R = 15;
    CAN1->FA1R = 15;
#endif
    CAN1->FMR &= ~CAN_FMR_FINIT;
    CAN1->MCR &= ~CAN_MCR_INRQ;
    while (CAN1->MSR & CAN_MSR_INAK) {}
}


static void transmit(uint32_t tir, uint32_t low, uint32_t high, unsigned dlc)
{
    while (!(CAN1->TSR & CAN_TSR_TME0)) {}
    CAN1->sTxMailBox[0].TDTR = dlc;
    CAN1->sTxMailBox[0].TDLR = low;
    CAN1->sTxMailBox[0].TDHR = high;
    CAN1->sTxMailBox[0].TIR = tir | CAN_TI0R_TXRQ;
}

static void reply(unsigned op, uint32_t low, uint32_t high, unsigned dlc)
{
    transmit((CAN_EXT(op, address) << 3) | CAN_TI0R_IDE, low, high, dlc);
}

/* INFO 的载荷布局见公共头文件。UID 按两个小端分片读取。 */
static void describe(unsigned cmd, unsigned part, unsigned app, unsigned slot, unsigned version)
{
    const uint32_t *uid = (const uint32_t *)UID_BASE;
    if (cmd == GET_UID) {
        if (part) reply(UID_HI, uid[2], 0, 4);
        else reply(UID_LO, uid[0], uid[1], 8);
    } else {
        reply(INFO, app | (slot << 8) | (BOOT_VERSION << 16) | (BOARD_VERSION << 24),
              version, 8);
    }
}
