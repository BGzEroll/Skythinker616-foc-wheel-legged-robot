#pragma once
#include <stdbool.h>
#include <stdint.h>

bool can_init(void);
void can_poll(bool *stay);
void can_release(void);
