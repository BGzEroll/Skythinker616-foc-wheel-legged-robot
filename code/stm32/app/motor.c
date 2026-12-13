#include "board.h"
#include "encoder.h"
#include "motor.h"

static unsigned blink_ms;
static int angle, speed;

void motor_stop(void)
{
    drive_off();
}

void motor_init(void)
{
    encoder_init();
    angle = encoder_angle();
    GPIOB->CRH = (GPIOB->CRH & 0x0fffffff) | 0x20000000;
}

void motor_identify(void)
{
    blink_ms = 3000;
}

void motor_tick(void)
{
    if (blink_ms) {
        --blink_ms;
        GPIOB->BSRR = (blink_ms / 125) % 2 ? 1u << 15 : 1u << 31;
    }
    int now = encoder_angle();
    int delta = ((now - angle + 2048) & 4095) - 2048;
    speed += (delta * 1534 / 10 - speed) / 4;
    angle = now;
}

bool motor_feedback(unsigned seq, FeedbackFrame *feedback)
{
    if (angle > 4095) return false;
    feedback->angle_seq = angle | ((seq & 15u) << 12);
    feedback->speed_centi_rad_s = __SSAT(speed, 16);
    return true;
}
