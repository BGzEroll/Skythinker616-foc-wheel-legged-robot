#pragma once
#include "stm32f103x6.h"
#include "can_protocol.h"

#define IAP_BOOT_FLAG (*(volatile uint32_t *)0x200027F8u)
#define IAP_BOOT_MAGIC 0x49415031u

static inline void iap_request_boot(void)
{
    IAP_BOOT_FLAG = IAP_BOOT_MAGIC;
    NVIC_SystemReset();
}
