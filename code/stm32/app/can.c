#include "can.h"
#include "bxcan.h"
#include "motor.h"
#include "boot_interface.h"

static unsigned address, slot;
static uint32_t control_a;
static unsigned seq_a = 256;  /* 0..255 是有效序号。 */

bool can_init(void)
{
    address = device_address((const void *)UID_BASE);
    if (!can_configure(address)) return false;
    CAN1->sFilterRegister[2].FR1 = CONTROL_A << 21;
    CAN1->sFilterRegister[2].FR2 = (0x7feu << 21) | CAN_RI0R_IDE | CAN_RI0R_RTR;
    CAN1->sFilterRegister[3].FR1 = 0;
    CAN1->sFilterRegister[3].FR2 = (0x7ffu << 21) | CAN_RI0R_IDE | CAN_RI0R_RTR;
    CAN1->FS1R = 15;
    CAN1->FA1R = 15;
    return can_start();
}

static void management(unsigned cmd, unsigned len, uint8_t value)
{
    switch (cmd) {
    case ENTER_BOOT:
        motor_stop();
        IAP_BOOT_FLAG = IAP_BOOT_MAGIC;
        NVIC_SystemReset();
        break;
    case GET_UID:
        reply_uid(address, value);
        return;
    case ASSIGN_SLOT:
        if (len != 1 || value > SLOT_COUNT) return;
        motor_stop();
        slot = value;
        seq_a = 256;
        break;
    case IDENTIFY:
        motor_identify();
        break;
    case DISCOVER:
        break;
    default:
        return;
    }
    /* v2 的向量表保留字为零，v3 起从实际引导镜像读取版本。 */
    unsigned boot = IAP_VERSION_WORD;
    if (!boot) boot = 2;
    reply(address, INFO, 1 | (slot << 8) | (boot << 16), APP_VERSION, 8);
}

void can_poll(void)
{
    if (!(CAN1->RF0R & CAN_RF0R_FMP0)) return;
    CAN_FIFOMailBox_TypeDef *rx = &CAN1->sFIFOMailBox[0];
    unsigned id = rx->RIR, len = rx->RDTR & 15;
    uint32_t control = rx->RDHR;
    uint8_t value = rx->RDLR, seq = control >> 16;
    CAN1->RF0R = CAN_RF0R_RFOM0;
    if (id & CAN_RI0R_IDE) {
        management(id >> 27, len, value);
    } else if ((id >> 21) == STOP_ALL) {
        motor_stop();
        seq_a = 256;
    } else if (slot && len == 8) {
        if ((id >> 21) == CONTROL_A) {
            control_a = control;
            seq_a = seq;
        } else if (seq == seq_a) {
            seq_a = 256;
            if (slot <= 3) control = control_a;
            unsigned flags = control >> 24;
            motor_command(slot, (int16_t)control, flags);
            union { WheelFeedback feedback; uint32_t words[2]; } f;
            if (motor_feedback(seq, &f.feedback)) {
                bool extended = (slot == 3 || slot == 6) && (flags & WHEEL_SPEED);
                transmit((FEEDBACK_BASE + slot - 1) << 21, f.words[0], f.words[1], extended ? 8 : 4);
            }
        }
    }
}
