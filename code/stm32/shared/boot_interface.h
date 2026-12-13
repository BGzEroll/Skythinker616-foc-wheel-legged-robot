#pragma once

/* 复位交接。栈顶以上的 8 字节由两个链接脚本共同保留。 */
#define IAP_BOOT_FLAG (*(volatile uint32_t *)0x200027F8u)
#define IAP_BOOT_MAGIC 0x49415031u
#define IAP_VERSION_WORD (*(const volatile uint32_t *)0x08000020u)
