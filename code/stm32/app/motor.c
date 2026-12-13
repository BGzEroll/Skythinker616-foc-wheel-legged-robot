#include "board.h"
#include "encoder.h"
#include "motor.h"
#include "foc.h"

static unsigned drive_slot, blink_ms;
static int direction, zero, kp, ki_q16, delta_max, i_max, u_max, v_max, phase_scale;
static unsigned lead_cycles;
static volatile int target;
static volatile uint32_t field;
static unsigned field_limit;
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
}

int motor_busy(void) { return timeout != 0; }

/* 关节固定磁场直接使用下发的电角度，不依赖转子零偏。 */
void motor_config(unsigned slot, const Params *p)
{
    motor_stop();
    drive_slot=0;
    if (!p) return;
    const int32_t *v=p->v;
    encoder_configure(v[P_PLL],v[P_SF],v[P_FTH]);
    if (!wheel_slot(slot)) {
        field_limit=v[P_UMAX];
        GPIOA->CRL = (GPIOA->CRL & ~0xfffu) | 0xaaa;
        return;
    }
    if (!v[P_DIR]) return;
    direction=v[P_DIR]; zero=v[P_ZERO]; phase_scale=v[P_POLES]*16;
    kp=v[P_KP]; ki_q16=(v[P_KI]*65536+500)/1000;
    delta_max=(v[P_DELTA]*65536+500)/1000;
    i_max=v[P_IMAX]*65536; u_max=v[P_UMAX]*65536;
    v_max=v[P_VMAX]; lead_cycles=v[P_LEAD]*64;
    drive_slot=slot;
    GPIOA->CRL = (GPIOA->CRL & ~0xfffu) | 0xaaa;
}

void motor_identify(void) { blink_ms = 3000; }

void motor_field(uint16_t phase, uint8_t amplitude)
{
    unsigned counts=2u*amplitude;
    if (!counts || counts>field_limit || !encoder_configured()) {
        motor_stop();
        fault=counts!=0;
        return;
    }
    if (fault) return;
    field=(counts<<16)|phase;
    timeout=240;
}

void motor_command(unsigned slot, int ref, unsigned flags)
{
    if (!drive_slot || !encoder_configured()) {
        motor_stop();
        return;
    }
    if (slot != drive_slot || flags != (CONTROL_ENABLE | WHEEL_SPEED) ||
        ref < -v_max || ref > v_max) {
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
    /* 小误差快速消除静差，大阶跃限制单拍积分增量。 */
    int delta = (int)(((int64_t)error * ki_q16) >> 16);
    if (delta > delta_max) delta = delta_max;
    if (delta < -delta_max) delta = -delta_max;
    int candidate = integral + delta;
    if (candidate > i_max) candidate = i_max;
    if (candidate < -i_max) candidate = -i_max;
    int u = kp*error + candidate;
    if (u > u_max) return u_max >> 8;
    if (u < -u_max) return -(u_max >> 8);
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
    int speed_limit=(drive_slot ? 50 : 12)*65536;
    if (timeout && (!ok || speed > speed_limit || speed < -speed_limit || !--timeout)) {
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
        if (drive_slot) duty = enabled ? velocity_pi(speed) : 0;
        if (enabled && drive_slot) {
            ++pi_count;
            if (duty > peak_pos) peak_pos = duty;
            if (duty < peak_neg) peak_neg = duty;
            if (duty == (u_max >> 8) || duty == -(u_max >> 8)) ++saturated;
        }
    }

    /* 估算采样、传输和下个 PWM 中点合计提前量，另加样本年龄。 */
    int horizon = ok ? (int)((age + lead_cycles)*64/1000) : 0;
    int angle = r.angle + ((r.rate*horizon) >> 12);
    unsigned phase = direction * ((((int64_t)angle * phase_scale) >> 12) + 16384) - zero;
    if (!drive_slot) {
        uint32_t v=field;
        phase=(uint16_t)v;
        duty=enabled ? (int)(v>>16)*256 : 0;
    }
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
