#include "board.h"
#include "encoder.h"
#include "motor.h"
#include "foc.h"

/* 当前两块轮板双向扫电角标定。机械正方向取各自 AS5600 递增方向。 */
static const struct {
    uint32_t uid[3];
    int direction, zero;
    int kp, ki;
} wheel[] = {
    {{0x05d9ff39,0x39375746,0x43065522}, -1, 43846, 38, 1200},
    {{0x05d9ff33,0x38305450,0x43235770},  1, 49791, 44, 1000}
};

static unsigned wheel_slot, blink_ms;
static int direction, zero, kp, ki_q16;
static volatile int target;
static volatile unsigned timeout, fault, armed_trace;
static int integral, duty;
static volatile WheelFeedback feedback;
static volatile unsigned ticks, cycles, longest, longest_pi, missed, lag, max_gap;
static unsigned previous;
static volatile int peak_pos, peak_neg;
static volatile unsigned saturated, pi_count;

void motor_stop(void)
{
    timeout = 0;
    drive_off();
    integral = duty = 0;
}

void motor_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    encoder_init();
    GPIOB->CRH = (GPIOB->CRH & 0x0fffffff) | 0x20000000;
    const volatile uint32_t *uid = (const volatile uint32_t *)UID_BASE;
    for (unsigned i = 0; i < 2; i++) {
        const uint32_t *id = wheel[i].uid;
        if (uid[0] == id[0] && uid[1] == id[1] && uid[2] == id[2]) {
            wheel_slot = 3 + i * 3;
            direction = wheel[i].direction;
            zero = wheel[i].zero;
            kp = wheel[i].kp;
            ki_q16 = (wheel[i].ki * 65536 + 500) / 1000; /* Ki × 1 ms */
        }
    }

    /* CH4 下降计数比较，距三相预装载在零点锁存还有 1280 个时钟。 */
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    TIM2->ARR = PWM_TOP;
    TIM2->CCMR1 = 0x6868;
    TIM2->CCMR2 = 0x68;
    TIM2->CCER = 0x111;
    TIM2->CCR1 = TIM2->CCR2 = TIM2->CCR3 = 800;
    TIM2->CCR4 = 1280;
    TIM2->EGR = 1;
    TIM2->SR = 0;
    TIM2->DIER = TIM_DIER_CC4IE;
    NVIC_SetPriority(TIM2_IRQn, 0);
    NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CR1 = TIM_CR1_ARPE | TIM_CR1_CMS_0 | TIM_CR1_CEN;
    if (wheel_slot) GPIOA->CRL = (GPIOA->CRL & ~0xfffu) | 0xaaa;
}

void motor_identify(void) { blink_ms = 3000; }

void motor_command(unsigned slot, int ref, unsigned flags)
{
    if (!wheel_slot) return;
    if (slot != wheel_slot || flags != (CONTROL_ENABLE | WHEEL_SPEED) ||
        ref < -4000 || ref > 4000) {
        motor_stop();
        if (!(flags & CONTROL_ENABLE)) fault = 0;
        return;
    }
    if (armed_trace && (ref == 738 || ref == 200)) {
        armed_trace = 0;
        encoder_record();
    }
    target = ref * 65536 / 100;
    timeout = 240; /* 12 ms */
}

/* 速度为 Q16.16 rad/s，积分为 Q16.16 PWM 计数。 */
static int velocity_pi(int speed)
{
    int error = target - speed;
    /* 小误差快速消除静差，大阶跃每毫秒最多积累一个调制计数。 */
    int delta = (int)(((int64_t)error * ki_q16) >> 16);
    if (delta > 65536) delta = 65536;
    if (delta < -65536) delta = -65536;
    int candidate = integral + delta;
    if (candidate > MOD_LIMIT*65536) candidate = MOD_LIMIT*65536;
    if (candidate < -MOD_LIMIT*65536) candidate = -MOD_LIMIT*65536;
    int u = kp*error + candidate;
    if (u > MOD_LIMIT*65536) return MOD_LIMIT*256;
    if (u < -MOD_LIMIT*65536) return -MOD_LIMIT*256;
    integral = candidate;
    return u >> 8;
}

void TIM2_IRQHandler(void)
{
    unsigned start = DWT->CYCCNT;
    TIM2->SR = ~TIM_SR_CC4IF;
    int latency = 1280 - (int)TIM2->CNT;
    if (latency > (int)lag) lag = latency;
    if (previous && start-previous > max_gap) max_gap = start-previous;
    previous = start;
    Rotor r = encoder_latest();
    unsigned age = start - r.stamp;
    int speed = (int)(((int64_t)r.rate * 25133) >> 10);
    int ok = r.stamp && age < 32000;
    if (timeout && (!ok || speed > 50*65536 || speed < -50*65536 || !--timeout)) {
        fault = 1;
        motor_stop();
    }
    int enabled = timeout && !fault;
    int pi = ++ticks % 20 == 0;
    if (pi) {
        if (blink_ms) {
            --blink_ms;
            GPIOB->BSRR = (blink_ms / 125) % 2 ? 1u << 15 : 1u << 31;
        }
        duty = enabled ? velocity_pi(speed) : 0;
        if (enabled) {
            ++pi_count;
            if (duty > peak_pos) peak_pos = duty;
            if (duty < peak_neg) peak_neg = duty;
            if (duty == MOD_LIMIT*256 || duty == -MOD_LIMIT*256) ++saturated;
        }
    }

    /* 估算采样、传输和下个 PWM 中点合计提前 0.20 ms，另加样本年龄。 */
    int horizon = ok ? (int)((age + 12800)*64/1000) : 0;
    int angle = r.angle + ((r.rate*horizon) >> 12);
    unsigned phase = direction * (((angle * 112) >> 12) + 16384) - zero;
    modulate(phase, duty);
    if (enabled) GPIOA->BSRR = GPIO_BSRR_BS3;
    unsigned elapsed = DWT->CYCCNT - start;
    if (latency < 0 || elapsed + latency >= 1280) ++missed;

    feedback.encoder.angle_seq = r.raw;
    feedback.encoder.speed_centi_rad_s = (speed*100)/65536;
    feedback.drive = wheel_drive((int)(((int64_t)integral*100)/65536),
                                 duty/256, ok && !fault, enabled);
    elapsed = DWT->CYCCNT - start;
    cycles += elapsed;
    if (pi) {
        if (elapsed > longest_pi) longest_pi = elapsed;
    } else if (elapsed > longest) longest = elapsed;
}

bool motor_feedback(unsigned seq, WheelFeedback *f)
{
    __disable_irq();
    *f = feedback;
    __enable_irq();
    f->encoder.angle_seq |= (seq & 15u) << 12;
    return true;
}

void motor_query(unsigned key, uint32_t words[2])
{
    switch (key) {
    case 0: words[0] = ticks; words[1] = encoder_stat(0); break;
    case 1: words[0] = cycles; words[1] = missed; break;
    case 2: words[0] = longest; words[1] = longest_pi; break;
    case 3: words[0] = lag; words[1] = max_gap; break;
    case 4: words[0] = encoder_stat(1); words[1] = encoder_stat(2); break;
    case 5: words[0] = encoder_stat(3); words[1] = encoder_stat(5); break;
    case 6: armed_trace = 1; break;
    case 7: words[0] = peak_pos; words[1] = -peak_neg; break;
    case 8: words[0] = saturated; words[1] = pi_count; break;
    default: encoder_trace(key-16, words);
    }
}
