#pragma once
#include <math.h>
#include <stdlib.h>
#include "robot_config.h"

typedef struct {
    unsigned us;
    uint16_t angle[6];
    int16_t speed[4];
    uint8_t enabled, valid;
    int16_t wheel[2], pitch, rate, ref, duty[2], differential;
} Sample;

static inline int offset(unsigned a,unsigned origin)
{
    return (int)((a-origin+2048)&4095)-2048;
}
