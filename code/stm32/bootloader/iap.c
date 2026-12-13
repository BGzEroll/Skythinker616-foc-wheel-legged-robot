#include <stdbool.h>
#include "board.h"

#define FLASH_PAGE_SIZE 1024u
#define APP_START ((uintptr_t)__app_start)
#define APP_END   ((uintptr_t)__app_end)
#define FLASH_ERRORS (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)

extern const uint8_t __app_start[], __app_end[], __stack_top[];
void iap_jump(uint32_t stack, uint32_t entry) __attribute__((noreturn));

/* The length is programmed last. Erased flash has an invalid length. */
struct image_info {
    uint16_t size;
    uint16_t reserved;
    uint32_t crc;
};

static uint16_t image_size;
static uint16_t received;
static uint32_t expected_crc;

static void flash_unlock(void)
{
    FLASH->KEYR = 0x45670123u;
    FLASH->KEYR = 0xCDEF89ABu;
    FLASH->SR = FLASH_SR_EOP | FLASH_ERRORS;
}

static bool flash_done(void)
{
    while (FLASH->SR & FLASH_SR_BSY) {}
    uint32_t status = FLASH->SR;
    FLASH->SR = FLASH_SR_EOP | FLASH_ERRORS;
    return (status & FLASH_ERRORS) == 0;
}

static bool erase_page(uintptr_t address)
{
    FLASH->CR = FLASH_CR_PER;
    FLASH->AR = address;
    FLASH->CR = FLASH_CR_PER | FLASH_CR_STRT;
    return flash_done();
}

static bool write_halfword(uintptr_t address, uint16_t data)
{
    if (data == UINT16_MAX) {
        return true;
    }
    FLASH->CR = FLASH_CR_PG;
    *(volatile uint16_t *)address = data;
    return flash_done();
}

static bool size_valid(uint16_t size)
{
    return size >= 36u && size <= APP_END - APP_START;
}

static bool image_valid(uint16_t size, uint32_t crc)
{
    const volatile uint32_t *vectors = (const volatile uint32_t *)APP_START;
    uint32_t stack = vectors[0];
    uint32_t reset = vectors[1];
    uint32_t entry = reset & ~1u;
    return size_valid(size) && vectors[7] == APP_MAGIC &&
           stack > SRAM_BASE && stack <= (uintptr_t)__stack_top && (stack & 7u) == 0 &&
           (reset & 1u) && entry >= APP_START + 8u && entry <= APP_START + size - 2u &&
           can_crc32((const void *)APP_START, size) == crc;
}

static uint8_t begin_update(uint16_t size, uint32_t crc)
{
    if (!size_valid(size)) {
        return BAD_FRAME;
    }
    if (image_size == size && expected_crc == crc && received == 0) {
        return OK; /* BEGIN reply was lost before the first DATA frame. */
    }

    image_size = 0;
    received = 0;
    uintptr_t info_page = APP_END & ~(uintptr_t)(FLASH_PAGE_SIZE - 1u);
    flash_unlock();
    bool ok = erase_page(info_page);
    for (uintptr_t page = APP_START; ok && page < info_page && page < APP_START + size;
         page += FLASH_PAGE_SIZE) {
        ok = erase_page(page);
    }
    FLASH->CR = FLASH_CR_LOCK;
    if (!ok) {
        return FLASH_ERROR;
    }

    image_size = size;
    expected_crc = crc;
    return OK;
}

static uint8_t receive_data(uint16_t offset, const uint16_t *data)
{
    if (!image_size) return BAD_STATE;
    if (offset < received && offset == ((received - 1u) / 6u) * 6u) return OK;
    if (offset != received || received == image_size) return BAD_OFFSET;

    unsigned count = image_size - received;
    if (count > 6) count = 6;
    flash_unlock();
    bool ok = true;
    for (unsigned i = 0; ok && i < count; i += 2) {
        uint16_t v = data[i / 2];
        if (i + 1 == count) v |= 0xff00;
        ok = write_halfword(APP_START + offset + i, v);
    }
    FLASH->CR = FLASH_CR_LOCK;
    if (!ok) {
        image_size = 0;
        return FLASH_ERROR;
    }
    received += count;
    return OK;
}

static uint8_t finish_update(void)
{
    if (!image_size || received != image_size) {
        return BAD_STATE;
    }
    const volatile struct image_info *info = (const volatile struct image_info *)APP_END;
    if (info->size == image_size) {
        return OK;
    }
    if (!image_valid(image_size, expected_crc)) {
        image_size = 0;
        return BAD_IMAGE;
    }

    flash_unlock();
    bool ok = write_halfword((uintptr_t)&info->crc, expected_crc) &&
              write_halfword((uintptr_t)&info->crc + 2, expected_crc >> 16) &&
              write_halfword((uintptr_t)&info->size, image_size);
    FLASH->CR = FLASH_CR_LOCK;
    if (!ok) {
        image_size = 0;
        return FLASH_ERROR;
    }
    return OK;
}

void firmware_main(void)
{
    board_init();
    bool stay = ((RCC->CSR & RCC_CSR_SFTRSTF) && IAP_BOOT_FLAG == IAP_BOOT_MAGIC)
                || button_pressed();
    RCC->CSR |= RCC_CSR_RMVF;
    IAP_BOOT_FLAG = 0;
    can_init();
    const volatile struct image_info *info = (const volatile struct image_info *)APP_END;
    SysTick->LOAD = 2400000 - 1; // 64 MHz / 8, 300 ms
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_ENABLE_Msk;
    for (;;) {
        if (!stay && (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk)) {
            stay = true;
            if (image_valid(info->size, info->crc)) {
                const uint32_t *vectors = (const uint32_t *)APP_START;
                SysTick->CTRL = 0;
                SCB->VTOR = APP_START;
                __DSB();
                __ISB();
                iap_jump(vectors[0], vectors[1]);
            }
        }
        if (!(CAN1->RF0R & CAN_RF0R_FMP0)) continue;
        CAN_FIFOMailBox_TypeDef *rx = &CAN1->sFIFOMailBox[0];
        unsigned cmd = rx->RIR >> 27;
        unsigned len = rx->RDTR & 15;
        union { uint32_t w[2]; uint16_t h[4]; } msg = {{rx->RDLR, rx->RDHR}};
        CAN1->RF0R = CAN_RF0R_RFOM0;
        unsigned status = BAD_FRAME;
        switch (cmd) {
        case DISCOVER:
        case GET_UID:
            describe(cmd, msg.h[0] & 255, 0, 0, 0);
            continue;
        case ENTER_BOOT:
            stay = true;
            status = OK;
            break;
        case BEGIN_UPDATE:
            if (stay && len == 6)
                status = begin_update(msg.h[0], (msg.w[0] >> 16) | (msg.w[1] << 16));
            break;
        case WRITE_DATA:
            if (len == 8) status = receive_data(msg.h[0], msg.h + 1);
            break;
        case FINISH_UPDATE:
            status = finish_update();
            break;
        case RUN_APP:
            status = image_valid(info->size, info->crc) ? OK : BAD_IMAGE;
            break;
        default:
            continue;
        }
        reply(ACK, cmd | (status << 8) | ((uint32_t)received << 16), 0, 4);
        if (cmd == RUN_APP && status == OK) {
            while (!(CAN1->TSR & CAN_TSR_TME0)) {}
            NVIC_SystemReset();
        }
    }
}
