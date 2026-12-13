#pragma once
#include <stdbool.h>
#include <stdint.h>

bool app_valid(void);
uint8_t begin_update(uint16_t size, uint32_t crc);
uint8_t receive_data(uint16_t offset, const uint16_t *data);
uint8_t finish_update(void);
uint16_t bytes_received(void);
