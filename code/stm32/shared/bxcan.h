#pragma once
#include <stdbool.h>
#include "stm32f103x6.h"
#include "can_protocol.h"

/* 轮询次数有上限，CAN 总线异常不能阻塞启动或复位。 */
static inline bool can_wait(volatile uint32_t *reg, uint32_t mask, uint32_t value)
{
    for (unsigned n = 0; n < 64000; ++n)
        if ((*reg & mask) == value) return true;
    return false;
}

static inline void can_reset(void)
{
    RCC->APB1RSTR |= RCC_APB1RSTR_CAN1RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_CAN1RST;
}

static inline bool can_configure(uint32_t address)
{
    GPIOA->CRH = (GPIOA->CRH & ~(GPIO_CRH_CNF12 | GPIO_CRH_MODE12)) |
                 GPIO_CRH_CNF12_1 | GPIO_CRH_MODE12;
    RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;
    can_reset();
    CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_ABOM;
    if (!can_wait(&CAN1->MSR, CAN_MSR_INAK, CAN_MSR_INAK)) return false;
    /* 1 Mbit/s，BRP 2，BS1 11，BS2 4。 */
    CAN1->BTR = (10u << CAN_BTR_TS1_Pos) | (3u << CAN_BTR_TS2_Pos) | 1u;

    CAN1->FMR |= CAN_FMR_FINIT;
    CAN1->FS1R = 3;
    CAN1->sFilterRegister[0].FR1 = (address << 3) | CAN_RI0R_IDE;
    CAN1->sFilterRegister[0].FR2 = (BROADCAST << 3) | CAN_RI0R_IDE | CAN_RI0R_RTR;
    CAN1->sFilterRegister[1].FR1 = (CAN_EXT(DISCOVER, BROADCAST) << 3) | CAN_RI0R_IDE;
    CAN1->sFilterRegister[1].FR2 = 0xfffffffe;
    CAN1->FA1R = 3;
    return true;
}

static inline bool can_start(void)
{
    CAN1->FMR &= ~CAN_FMR_FINIT;
    CAN1->MCR &= ~CAN_MCR_INRQ;
    return can_wait(&CAN1->MSR, CAN_MSR_INAK, 0);
}

static inline void transmit(uint32_t tir, uint32_t low, uint32_t high, unsigned dlc)
{
    if (!(CAN1->TSR & CAN_TSR_TME0)) return;
    CAN1->sTxMailBox[0].TDTR = dlc;
    CAN1->sTxMailBox[0].TDLR = low;
    CAN1->sTxMailBox[0].TDHR = high;
    CAN1->sTxMailBox[0].TIR = tir | CAN_TI0R_TXRQ;
}

static inline void reply(unsigned address, unsigned op, uint32_t low, uint32_t high, unsigned dlc)
{
    transmit((CAN_EXT(op, address) << 3) | CAN_TI0R_IDE, low, high, dlc);
}

static inline void reply_uid(unsigned address, unsigned part)
{
    const uint32_t *uid = (const uint32_t *)UID_BASE;
    if (part) reply(address, UID_HI, uid[2], 0, 4);
    else reply(address, UID_LO, uid[0], uid[1], 8);
}
