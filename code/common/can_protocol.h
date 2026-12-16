#pragma once
#include <stdint.h>

#ifdef __cplusplus
#define CAN_STATIC_ASSERT static_assert
#else
#define CAN_STATIC_ASSERT _Static_assert
#endif

/* 标准帧用于实时控制。槽位 1..6，仅驻留 RAM。 */
enum {
    STOP_ALL = 0, CONTROL_A = 0x080, CONTROL_B = 0x081,
    FEEDBACK_BASE = 0x110, SLOT_COUNT = 6, CONTROL_ENABLE = 1, WHEEL_SPEED = 2,
    JOINT_FIELD = 0x40, FIXED_BALANCE = JOINT_FIELD | WHEEL_SPEED | CONTROL_ENABLE,
    VMC_BALANCE = FIXED_BALANCE | 4,  /* 0x47，幅值每单位 4 个 PWM 计数 */
    JOINT_UQ = 0x48, UQ_BALANCE = JOINT_UQ | WHEEL_SPEED | CONTROL_ENABLE,
    MAX_IMAGE = 28664
};

typedef struct {
    int16_t joint[2];  /* 0x48/0x4B 前后关节 Uq，单位为 PWM 计数 */
    int16_t wheel;  /* WHEEL_SPEED 置位时为 0.01 rad/s */
    uint8_t sequence, flags;
} ControlFrame;
CAN_STATIC_ASSERT(sizeof(ControlFrame)==8,"CAN control frame");

/* 仅用于支架试验。A/B 两帧分别为左/右，前关节在前，车轮保持关闭。 */
typedef struct {
    uint16_t phase[2];       /* 65536 计数/电周期 */
    uint8_t amplitude[2];    /* 每单位 2 个 PWM 计数，零为关闭 */
    uint8_t sequence, flags;
} JointFrame;
CAN_STATIC_ASSERT(sizeof(JointFrame)==8,"CAN joint field frame");

typedef struct {
    uint16_t angle_seq;
    int16_t speed_centi_rad_s;
} FeedbackFrame;

typedef struct {
    FeedbackFrame encoder;
    uint32_t drive;
} WheelFeedback;

/* v1.3：积分 18 位（0.01 计数），有符号幅值 11 位，bit30 有效，bit31 使能。 */
static inline uint32_t wheel_drive(int integral_centi, int duty, int valid, int enabled)
{
    return ((uint32_t)integral_centi & 0x3ffff) | (((uint32_t)duty & 0x7ff) << 18)
        | ((uint32_t)valid << 30) | ((uint32_t)enabled << 31);
}

static inline int wheel_integral(uint32_t drive)
{
    return (int)((drive & 0x3ffff) ^ 0x20000) - 0x20000;
}

static inline int wheel_duty(uint32_t drive)
{
    return (int)(((drive >> 18) & 0x7ff) ^ 0x400) - 0x400;
}

static inline int wheel_status(uint32_t drive)
{
    return ((drive >> 30) & 1) | ((drive >> 24) & 128);
}

/* 扩展帧 [消息类型 5 位 | 地址 24 位]，多字节数据小端。 */
enum {
    DISCOVER = 0x10, INFO, GET_UID, UID_LO, UID_HI, ASSIGN_SLOT, IDENTIFY, WHEEL_QUERY, WHEEL_DATA,
    ENTER_BOOT = 0x18, BEGIN_UPDATE, WRITE_DATA, ACK, FINISH_UPDATE, RUN_APP
};
#define APP_MAGIC 0x324c4857u  /* WHL2，向量表保留字 7 */
#define BROADCAST 0xffffffu
#define CAN_EXT(type, addr) (((uint32_t)(type) << 24) | (addr))

enum {
    OK, BAD_FRAME, BAD_STATE, BAD_OFFSET, FLASH_ERROR, BAD_IMAGE
};
typedef struct {
    uint8_t app, slot, boot, reserved;
    uint16_t version, flags;  /* 应用版本从高到低为主 6 位、次 5 位、修订 5 位 */
} DeviceInfo;

static inline uint32_t can_crc32(const void *buf, unsigned size)
{
    const uint8_t *data = (const uint8_t *)buf;
    uint32_t crc = UINT32_MAX;
    while (size--) {
        crc ^= *data++;
        for (unsigned i = 0; i < 8; i++)
            crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0);
    }
    return ~crc;
}

static inline uint32_t device_address(const void *uid)
{
    uint32_t id = can_crc32(uid, 12) & BROADCAST;
    return id == BROADCAST ? 0 : id;
}
