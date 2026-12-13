#include "board.h"
#include "encoder.h"
#include "motor.h"

/* 当前两块轮板双向扫电角标定。机械正方向取各自 AS5600 递增方向。 */
static const struct {
    uint32_t uid[3];
    int direction, zero;
} wheel[] = {
    {{0x05d9ff39,0x39375746,0x43065522}, -1, 43846},
    {{0x05d9ff33,0x38305450,0x43235770},  1, 49791}
};

static unsigned blink_ms, wheel_slot, timeout;
static int angle, speed, target, integral, duty;
static uint8_t status;

void motor_stop(void)
{
    drive_off();
    timeout = 0;
    integral = duty = 0;
}

void motor_init(void)
{
    encoder_init();
    angle = encoder_angle(&status);
    GPIOB->CRH = (GPIOB->CRH & 0x0fffffff) | 0x20000000;
    const volatile uint32_t *uid = (const volatile uint32_t *)UID_BASE;
    for (unsigned i = 0; i < 2; i++) {
        const uint32_t *id = wheel[i].uid;
        if (uid[0] == id[0] && uid[1] == id[1] && uid[2] == id[2])
            wheel_slot = 3 + i * 3;
    }
    if (!wheel_slot) return;

    /* TIM2，64 MHz / (2 × 1600)，PA0/1/2 三相中心对齐 PWM。 */
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    TIM2->ARR = 1600;
    TIM2->CCMR1 = 0x6868;
    TIM2->CCMR2 = 0x68;
    TIM2->CCER = 0x111;
    TIM2->CCR1 = TIM2->CCR2 = TIM2->CCR3 = 800;
    TIM2->EGR = 1;
    TIM2->CR1 = 0xb1;
    GPIOA->CRL = (GPIOA->CRL & ~0xfffu) | 0xaaa;
}

void motor_identify(void)
{
    blink_ms = 3000;
}

void motor_command(unsigned slot, int ref, unsigned flags)
{
    if (!wheel_slot) return;
    if (slot != wheel_slot || flags != (CONTROL_ENABLE | WHEEL_SPEED) ||
        ref < -1000 || ref > 1000) {
        motor_stop();
        return;
    }
    target = ref * 10;
    timeout = 12;
}

static int limit(int x, int max)
{
    return x > max ? max : x < -max ? -max : x;
}

/* 一电周期 65536，抛物线近似正弦并校正。 */
static unsigned pwm(unsigned phase, int amplitude)
{
    int x = phase & 32767;
    int y = x * (32768 - x) >> 14;
    y -= (y * (16384 - y) >> 14) * 225 / 1000;
    int d = (amplitude * y + 8192) >> 14;
    return (phase & 32768) ? 800 - d : 800 + d;
}

void motor_tick(void)
{
    if (blink_ms) {
        --blink_ms;
        GPIOB->BSRR = (blink_ms / 125) % 2 ? 1u << 15 : 1u << 31;
    }
    int now = encoder_angle(&status);
    int delta = ((now - angle + 2048) & 4095) - 2048;
    angle = now;
    speed += (delta * 1534 - speed) / 6;  /* mrad/s */
    if (!timeout) return;
    if (!--timeout || !(status & 32) || now > 4095 || delta < -25 || delta > 25 ||
        speed < -12500 || speed > 12500) {
        motor_stop();
        return;
    }

    int error = target - speed;
    integral = limit(integral + error, 110000);
    duty = limit((32 * error + integral / 2) / 1000, 67);

    unsigned i = wheel_slot / 3 - 1;
    int dir = wheel[i].direction;
    unsigned phase = dir * (angle * 7 * 16 + (duty < 0 ? -16384 : 16384)) - wheel[i].zero;
    int amplitude = duty < 0 ? -duty : duty;
    TIM2->CCR1 = pwm(phase, amplitude);
    TIM2->CCR2 = pwm(phase + 43691, amplitude);
    TIM2->CCR3 = pwm(phase + 21845, amplitude);
    GPIOA->BSRR = GPIO_BSRR_BS3;
}

bool motor_feedback(unsigned seq, WheelFeedback *f)
{
    if (angle > 4095) return false;
    f->encoder.angle_seq = angle | ((seq & 15u) << 12);
    f->encoder.speed_centi_rad_s = __SSAT(speed / 10, 16);
    f->integral_centi = integral / 20;
    f->duty = duty;
    f->status = status | ((GPIOA->ODR & 8u) << 4);
    return true;
}
