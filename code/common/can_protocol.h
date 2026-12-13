#pragma once
#include <stdint.h>

/* 标准帧用于实时控制。槽位 1..6，仅驻留 RAM。 */
enum {
    STOP_ALL = 0, CONTROL_A = 0x080, CONTROL_B = 0x081,
    FEEDBACK_BASE = 0x110, SLOT_COUNT = 6, CONTROL_ENABLE = 1, WHEEL_SPEED = 2,
    MAX_IMAGE = 28664
};

typedef struct {
    int16_t joint_mv[2];
    int16_t wheel;  /* WHEEL_SPEED 置位时为 0.01 rad/s */
    uint8_t sequence, flags;
} ControlFrame;

typedef struct {
    uint16_t angle_seq;
    int16_t speed_centi_rad_s;
} FeedbackFrame;

typedef struct {
    FeedbackFrame encoder;
    int16_t integral_centi; /* PI 积分输出，0.01 PWM 计数 */
    int8_t duty;
    uint8_t status;         /* bit0 为角度有效，bit7 为 PA3 */
} WheelFeedback;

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
    const uint8_t *data = buf;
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
