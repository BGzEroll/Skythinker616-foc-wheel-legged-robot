#include "board.h"

static unsigned slot;
static unsigned blink_until;
static uint32_t ms;

/* 本阶段只验证控制时序和编码器反馈，PA3 始终为低。 */
#define SCL (1u << 6)
#define SDA (1u << 7)
static void line(unsigned pin, int high)
{
    GPIOB->BSRR = high ? pin : pin << 16;
    for (volatile int i = 0; i < 7; i++) __NOP();
}

static void start(void)
{
    line(SDA, 1); line(SCL, 1); line(SDA, 0); line(SCL, 0);
}

static int bit(int value)
{
    line(SDA, value); line(SCL, 1);
    int b = !!(GPIOB->IDR & SDA);
    line(SCL, 0);
    return b;
}

static void write8(int v)
{
    for (int i = 7; i >= 0; --i) bit((v >> i) & 1);
    bit(1);
}

static int read8(int last)
{
    int v = 0;
    for (int i = 0; i < 8; ++i) v = 2 * v + bit(1);
    bit(last);
    return v;
}

static int angle(void)
{
    start(); write8(0x6c); write8(0x0c);
    start(); write8(0x6d);
    int hi = read8(0);
    int lo = read8(1);
    line(SDA, 0); line(SCL, 1); line(SDA, 1);
    return hi * 256 + lo;
}

static void management(unsigned cmd, unsigned len, unsigned value)
{
    switch (cmd) {
    case ENTER_BOOT:
        iap_request_boot();
        break;
    case ASSIGN_SLOT:
        if (len != 1 || value > SLOT_COUNT) return;
        slot = value;
        break;
    case IDENTIFY:
        blink_until = ms + 3000;
        break;
    case DISCOVER:
    case GET_UID:
        break;
    default:
        return;
    }
    describe(cmd, value, 1, slot, APP_VERSION);
}

void firmware_main(void)
{
    board_init();
    can_init();
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    GPIOB->BSRR = SCL | SDA;
    GPIOB->CRL = (GPIOB->CRL & 0x00ffffff) | 0x66000000;
    GPIOB->CRH = (GPIOB->CRH & 0x0fffffff) | 0x20000000; // PB15 LED
    SysTick->LOAD = 63999;
    SysTick->VAL = 0;
    SysTick->CTRL = 5;
    int pos = angle(), speed = 0;
    unsigned seq_a = 256;
    for (;;) {
        if (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) {
            ++ms;
            GPIOB->BSRR = ms < blink_until && (ms / 125) % 2 ? 1u << 15 : 1u << 31;
            int now = angle();
            int delta = ((now - pos + 2048) & 4095) - 2048;
            speed += (delta * 1534 / 10 - speed) / 4;
            pos = now;
        }
        if (!(CAN1->RF0R & CAN_RF0R_FMP0)) continue;
        CAN_FIFOMailBox_TypeDef *rx = &CAN1->sFIFOMailBox[0];
        unsigned id = rx->RIR, len = rx->RDTR & 15;
        uint8_t value = rx->RDLR, seq = rx->RDHR >> 16;
        CAN1->RF0R = CAN_RF0R_RFOM0;
        if (id & CAN_RI0R_IDE) {
            management(id >> 27, len, value);
        } else if ((id >> 21) == STOP_ALL) {
            seq_a = 256;
        } else if (slot && len == 8) {
            if ((id >> 21) == CONTROL_A) {
                seq_a = seq;
            } else if (seq == seq_a && pos <= 4095) {
                uint32_t feedback = pos | ((seq & 15u) << 12) |
                                    ((uint32_t)(uint16_t)__SSAT(speed, 16) << 16);
                transmit((FEEDBACK_BASE + slot - 1) << 21, feedback, 0, 4);
                seq_a = 256;
            }
        }
    }
}
