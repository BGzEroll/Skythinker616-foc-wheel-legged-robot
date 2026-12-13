#include "flash.h"
#include "stm32f103x6.h"
#include "can_protocol.h"

#define FLASH_PAGE_SIZE 1024u
#define APP_START ((uintptr_t)__app_start)
#define APP_END   ((uintptr_t)__app_end)
#define FLASH_ERRORS (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)

extern const uint8_t __app_start[], __app_end[], __stack_top[];

/* The length is programmed last. Erased flash has an invalid length. */
struct image_info {
    uint16_t size;
    uint16_t reserved;
    uint32_t crc;
};

static uint16_t image_size;
static uint16_t received;
static uint32_t expected_crc;
static bool committed;
static const volatile struct image_info *const info = (const volatile struct image_info *)APP_END;

uint16_t bytes_received(void)
{
    return received;
}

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

uint8_t begin_update(uint16_t size, uint32_t crc)
{
    if (!size_valid(size)) {
        return BAD_FRAME;
    }
    if (image_size == size && expected_crc == crc && received == 0) {
        return OK; /* BEGIN reply was lost before the first DATA frame. */
    }

    committed = false;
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

uint8_t receive_data(uint16_t offset, const uint16_t *data)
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

uint8_t finish_update(void)
{
    if (!image_size || received != image_size) {
        return BAD_STATE;
    }
    if (committed) {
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
    committed = true;
    return OK;
}

bool app_valid(void)
{
    /* 仅复用本次 FINISH 已校验且成功提交的结果。复位清零后重新校验。 */
    return committed || image_valid(info->size, info->crc);
}
