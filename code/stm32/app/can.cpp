#include "can.h"
#include "frames.h"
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
    ParamFrame frame;
    __builtin_memcpy(&frame, &low, sizeof low);
    frame.value = int32_t(high);
    bool ok=false;
    if (slot && frame.op==PARAM_WRITE && !motor_busy() && param_valid(frame.key,frame.value)) {
        staged.v[frame.key]=frame.value;
        written |= 1u<<frame.key;
        ok=true;
    } else if (slot && frame.op==PARAM_APPLY && !motor_busy() && frame.key==PARAM_SCHEMA) {
        if (written==(1u<<PARAM_COUNT)-1 && can_crc32(&staged,sizeof staged)==high) {
            for(unsigned i=0;i<PARAM_COUNT;i++) active.v[i]=staged.v[i];
            motor_config(slot,&active);
            configured=1;
            checksum=high;
            written=0;
        }
        ok=configured && !written && checksum==high;
    } else if (configured && frame.op==PARAM_READ && frame.key<PARAM_COUNT) {
        frame.value=active.v[frame.key];
        ok=true;
    } else if (configured && frame.op==PARAM_CRC && encoder_configured()) {
        frame.value=int32_t(checksum);
        ok=true;
    }
    if (!ok) frame.op |= PARAM_FAIL;
    __builtin_memcpy(&low, &frame, sizeof low);
    reply(address, PARAM_REPLY, low, frame.value, 8);
}

static servo::ControlPair pair;
static unsigned invalid, dropped, overruns, bus_off;

extern "C" void CAN1_SCE_IRQHandler()
{
    CAN1->MSR = CAN_MSR_ERRI;
    if (CAN1->ESR & CAN_ESR_BOFF) {
        ++bus_off;
        pair.reset();
        motor_trip(Fault::bus);
    }
}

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
    NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 3);
    NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
    NVIC_SetPriority(CAN1_SCE_IRQn, 3);
    NVIC_EnableIRQ(CAN1_SCE_IRQn);
    CAN1->IER = CAN_IER_FMPIE0 | CAN_IER_ERRIE | CAN_IER_BOFIE;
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
        pair.reset();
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
    if (CAN1->RF0R & CAN_RF0R_FOVR0) {
        ++overruns;
        pair.reset();
    }
    CAN1->RF0R = CAN_RF0R_RFOM0 | CAN_RF0R_FOVR0;
    if (id & CAN_RI0R_IDE) {
        if ((id >> 27) == PARAM_REQ && len == 8) parameters(value,control);
        else if ((id >> 27) == WHEEL_QUERY && len == 2) {
            uint32_t words[2] = {};
            switch (value & 65535) {
            case 12: words[0] = invalid; words[1] = dropped; break;
            case 13: words[0] = overruns; words[1] = bus_off; break;
            case 14: words[0] = CAN1->ESR; words[1] = CAN1->TSR; break;
            default: motor_query(value & 65535, words);
            }
            reply(address, WHEEL_DATA, words[0], words[1], 8);
        } else management(id >> 27, len, value);
    } else if ((id >> 21) == STOP_ALL) {
        motor_stop();
        pair.reset();
    } else if (slot) {
        if (len != 8) {
            pair.reset();
            ++invalid;
            return;
        }
        if ((id >> 21) == CONTROL_A) {
            pair.first(value, control, DWT->CYCCNT);
            return;
        }
        if (!pair.accept(control, DWT->CYCCNT, motor_busy())) {
            ++invalid;
            return;
        }
        if (slot <= 3) {
            control = pair.control;
            value = pair.joints;
        }
        unsigned flags = control >> 24;
        bool fixed_balance = flags == FIXED_BALANCE || flags == VMC_BALANCE;
        bool uq = flags == JOINT_UQ || flags == UQ_BALANCE;
        bool joint_mode = (flags == JOINT_FIELD || fixed_balance || uq) && !wheel_slot(slot);
        if (joint_mode && configured) {
            unsigned index = (slot-1)%3;
            uint16_t joint = value >> (16*index);
            if (uq) motor_uq(int16_t(joint));
            else if (fixed_balance) motor_field(joint & 0xff00, (joint & 255) * (flags == VMC_BALANCE ? 4u : 2u));
            else motor_field(joint, 2u * ((control >> (8*index)) & 255));
        } else if (wheel_slot(slot)) {
            bool balance = fixed_balance || flags == UQ_BALANCE;
            motor_command(slot, int16_t(control), balance ? CONTROL_ENABLE | WHEEL_SPEED : flags);
        } else motor_stop();

        WheelFeedback feedback = motor_feedback(seq);
        uint32_t low;
        __builtin_memcpy(&low, &feedback.encoder, sizeof low);
        bool extended = joint_mode || (wheel_slot(slot) && (flags & WHEEL_SPEED));
        if (CAN1->TSR & CAN_TSR_TME0)
            transmit((FEEDBACK_BASE + slot - 1) << 21, low, feedback.drive, extended ? 8 : 4);
        else ++dropped;
    }
}
