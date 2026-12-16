#include "can.h"
#include "bxcan.h"
#include "motor.h"
#include "encoder.h"
#include "boot_interface.h"

static unsigned address, slot;
static Params staged, active;
static unsigned written, configured;
static uint32_t checksum;

static void parameters(uint32_t low, uint32_t high)
{
    union { uint32_t w[2]; ParamFrame f; } packet = {{low,high}};
    ParamFrame *f=&packet.f;
    bool ok=false;
    if (slot && f->op==PARAM_WRITE && !motor_busy() && param_valid(f->key,f->value)) {
        staged.v[f->key]=f->value;
        written |= 1u<<f->key;
        ok=true;
    } else if (slot && f->op==PARAM_APPLY && !motor_busy() && f->key==PARAM_SCHEMA) {
        if (written==(1u<<PARAM_COUNT)-1 && can_crc32(&staged,sizeof staged)==high) {
            for(unsigned i=0;i<PARAM_COUNT;i++) active.v[i]=staged.v[i];
            motor_config(slot,&active);
            configured=1;
            checksum=high;
            written=0;
        }
        ok=configured && !written && checksum==high;
    } else if (configured && f->op==PARAM_READ && f->key<PARAM_COUNT) {
        f->value=active.v[f->key];
        ok=true;
    } else if (configured && f->op==PARAM_CRC && encoder_configured()) {
        packet.w[1]=checksum;
        ok=true;
    }
    if (!ok) f->op |= PARAM_FAIL;
    reply(address,PARAM_REPLY,packet.w[0],packet.w[1],8);
}

static uint32_t control_a, joints_a;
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
    if (!can_start()) return false;
    NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 2);
    NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
    CAN1->IER = CAN_IER_FMPIE0;
    return true;
}

static void management(unsigned cmd, unsigned len, uint8_t value)
{
    switch (cmd) {
    case ENTER_BOOT:
        motor_stop();
        encoder_release();
        IAP_BOOT_FLAG = IAP_BOOT_MAGIC;
        NVIC_SystemReset();
        break;
    case GET_UID:
        reply_uid(address, value);
        return;
    case ASSIGN_SLOT:
        if (len != 1 || value > SLOT_COUNT) return;
        motor_config(0,0);
        written=configured=0;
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
    reply(address, INFO, 1 | (slot << 8) | (boot << 16), APP_VERSION | ((PARAM_SCHEMA | (configured && encoder_configured() ? PARAM_READY : 0)) << 16), 8);
}

extern "C" void USB_LP_CAN1_RX0_IRQHandler(void)
{
    if (!(CAN1->RF0R & CAN_RF0R_FMP0)) return;
    CAN_FIFOMailBox_TypeDef *rx = &CAN1->sFIFOMailBox[0];
    unsigned id = rx->RIR, len = rx->RDTR & 15;
    uint32_t control = rx->RDHR;
    uint32_t value = rx->RDLR;
    uint8_t seq = control >> 16;
    CAN1->RF0R = CAN_RF0R_RFOM0;
    if (id & CAN_RI0R_IDE) {
        if ((id >> 27) == PARAM_REQ && len == 8) parameters(value,control);
        else if ((id >> 27) == WHEEL_QUERY && len == 2) {
            uint32_t words[2] = {};
            motor_query(value & 65535, words);
            reply(address, WHEEL_DATA, words[0], words[1], 8);
        } else management(id >> 27, len, value);
    } else if ((id >> 21) == STOP_ALL) {
        motor_stop();
        seq_a = 256;
    } else if (slot && len == 8) {
        if ((id >> 21) == CONTROL_A) {
            control_a = control;
            joints_a = value;
            seq_a = seq;
        } else if (seq == seq_a) {
            seq_a = 256;
            if (slot <= 3) {
                control = control_a;
                value = joints_a;
            }
            unsigned flags = control >> 24;
            bool balance = flags == FIXED_BALANCE || flags == VMC_BALANCE;
            bool field = (flags == JOINT_FIELD || balance) && !wheel_slot(slot);
            if (field && configured) {
                unsigned index = (slot-1)%3;
                uint16_t joint = value >> (16*index);
                if (balance) motor_field(joint & 0xff00, (joint & 255) * (flags == VMC_BALANCE ? 4u : 2u));
                else motor_field(joint, 2u * ((control >> (8*index)) & 255));
            } else motor_command(slot, (int16_t)control, balance ? CONTROL_ENABLE | WHEEL_SPEED : flags);
            union { WheelFeedback feedback; uint32_t words[2]; } f;
            f.feedback = motor_feedback(seq);
            {
                bool extended = field || (wheel_slot(slot) && (flags & WHEEL_SPEED));
                transmit((FEEDBACK_BASE + slot - 1) << 21, f.words[0], f.words[1], extended ? 8 : 4);
            }
        }
    }
}
