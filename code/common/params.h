#pragma once
#include "can_protocol.h"
#include <stdbool.h>

/* 线上与 NVS 均用定标整数，小端。字段顺序属于 schema 1。 */
#define PARAM_FIELDS(X) \
    X(POLES, poles, 1, 31) \
    X(DIR, direction, -1, 1) \
    X(ZERO, electrical_zero, 0, 65535) \
    X(KP, kp, 0, 100) \
    X(KI, ki, 0, 5000) \
    X(DELTA, delta_milli, 0, 10000) \
    X(IMAX, integral_limit, 0, 923) \
    X(PLL, pll, 100, 700) \
    X(LEAD, lead_us, 0, 1000) \
    X(SF, sf, 0, 3) \
    X(FTH, fth, 0, 7) \
    X(UMAX, pwm_limit, 0, 923) \
    X(VMAX, speed_centi, 0, 4000) \
    X(MECH_DIR, mechanical_dir, -1, 1) \
    X(MECH_ZERO, mechanical_zero, 0, 4095) \
    X(RES, phase_mohm, 0, 100000) \
    X(IND, phase_uh, 0, 100000)
#define FIELD_ID(id,name,lo,hi) P_##id,
enum { PARAM_FIELDS(FIELD_ID) PARAM_COUNT };
#undef FIELD_ID
typedef struct { int32_t v[PARAM_COUNT]; } Params;
typedef struct { uint8_t op, seq; uint16_t key; int32_t value; } ParamFrame;
CAN_STATIC_ASSERT(sizeof(ParamFrame)==8,"CAN parameter frame");
enum {
    PARAM_REQ=0x1e, PARAM_REPLY=0x1f,
    PARAM_WRITE=1, PARAM_READ, PARAM_APPLY, PARAM_CRC, PARAM_FAIL=128,
    PARAM_SCHEMA=1, PARAM_READY=0x100
};
static inline bool param_valid(unsigned key, int32_t value)
{
    switch(key) {
#define RANGE(id,name,lo,hi) case P_##id: return value>=(lo) && value<=(hi);
        PARAM_FIELDS(RANGE)
#undef RANGE
    default: return false;
    }
}
static inline bool wheel_slot(unsigned slot) { return slot==3 || slot==6; }
