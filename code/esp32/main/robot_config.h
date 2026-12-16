#pragma once
#include "hub.h"

/* 校准时的六板顺序。更换板卡或拆装连杆后需要重新标定。 */
enum { MOTOR_APP_VERSION=(1<<10) | (6<<5) | 1 };  /* v1.6.1 */
static const UID motor_uid[SLOT_COUNT]={
    {{0x05d7ff35,0x37375742,0x43245267}}, {{0x05d8ff33,0x39344147,0x43025180}},
    {{0x05d9ff39,0x39375746,0x43065522}}, {{0x05d9ff32,0x37314e4b,0x43083064}},
    {{0x05d6ff36,0x3833424e,0x43104866}}, {{0x05d9ff33,0x38305450,0x43235770}}
};
typedef struct {
    uint16_t phase[4];
    int16_t travel[4];  /* 低位时 S1、S2、S4、S5 原始计数 */
    uint8_t amplitude[4];
} JointCalibration;

/* 与六块板 UID、安装方向和本车低位编码器零点配套。 */
static const JointCalibration joints={
    .phase={65354,38047,37865,31676}, .travel={855,3454,509,3690},
    .amplitude={196,196,196,196}
};
