#include "board.h"
#include "encoder.h"
#include "motor.h"
#include "foc.h"
#include "servo.h"

namespace {
using namespace servo;
static_assert(period == 2*PWM_TOP);
VelocityPI pi;
unsigned drive_slot, field_limit, lead_cycles;
int direction, zero, phase_scale, v_max;
volatile unsigned blink_ms, timeout, armed_trace;
volatile int target;
volatile uint32_t field;
volatile Fault fault;
int duty;
unsigned previous;
volatile unsigned ticks, cycles, longest, longest_pi, missed, lag, max_gap, max_write;
volatile int peak_pos, peak_neg;
volatile unsigned saturated, pi_count;
}

void motor_stop()
{
    timeout = 0;
    drive_off();
    pi.reset();
    duty = 0;
}

void motor_trip(Fault reason)
{
    fault = reason;
    motor_stop();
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
    TIM2->CCR4 = window;
    TIM2->EGR = 1;
    TIM2->SR = 0;
    TIM2->DIER = TIM_DIER_CC4IE;
    NVIC_SetPriority(TIM2_IRQn, 0);
    NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CR1 = TIM_CR1_ARPE | TIM_CR1_CMS_0 | TIM_CR1_CEN;
}

int motor_busy(void) { return timeout != 0; }

void motor_config(unsigned slot, const Params *p)
{
    motor_stop();
    drive_slot = field_limit = 0;
    if (!p) return;
    const auto *v = p->v;
    encoder_configure(v[P_PLL], v[P_SF], v[P_FTH], wheel_slot(slot));
    if (wheel_slot(slot)) {
        if (!v[P_DIR]) return;
        direction = v[P_DIR];
        zero = v[P_ZERO];
        phase_scale = v[P_POLES]*16;
        pi.configure(v);
        v_max = v[P_VMAX];
        lead_cycles = v[P_LEAD]*64;
        drive_slot = slot;
    } else {
        field_limit = v[P_UMAX];
    }
    GPIOA->CRL = (GPIOA->CRL & ~0xfffu) | 0xaaa;
}

void motor_identify() { blink_ms = 3000; }

static void refresh()
{
    // 不能在 FOC 刚触发停机后续上前一个使能指令。
    __disable_irq();
    if (fault == Fault::none) timeout = 12*hz/1000;
    __enable_irq();
}

void motor_field(uint16_t phase, unsigned counts)
{
    if (!counts) return motor_trip(Fault::none);
    if (counts > field_limit) return motor_trip(Fault::command);
    if (!encoder_configured()) return motor_trip(Fault::encoder);
    if (fault != Fault::none) return;
    field = (counts<<16) | phase;
    refresh();
}

void motor_command(unsigned slot, int ref, unsigned flags)
{
    if (!(flags & CONTROL_ENABLE)) return motor_trip(Fault::none);
    if (slot != drive_slot || flags != (CONTROL_ENABLE | WHEEL_SPEED) ||
        ref < -v_max || ref > v_max) return motor_trip(Fault::command);
    if (!encoder_configured()) return motor_trip(Fault::encoder);
    if (fault != Fault::none) return;
    if (armed_trace && (ref == 738 || ref == 200)) {
        armed_trace = 0;
        encoder_record();
    }
    target = ref * 65536 / 100;
    refresh();
}

extern "C" __attribute__((section(".ramfunc"))) void TIM2_IRQHandler()
{
    const unsigned start = DWT->CYCCNT;
    TIM2->SR = 0;
    const int latency = window - int(TIM2->CNT);
    const unsigned gap = start - previous;
    const bool running = timeout != 0;
    const bool wheel = drive_slot != 0;
    unsigned phase = 0;
    if (running) {
        const Rotor r = encoder_latest();
        const unsigned age = start - r.stamp;
        const int limit = (wheel ? 50 : 12)*65536;
        if (fault != Fault::none) motor_stop();
        else if (!encoder_configured() || age >= stale) motor_trip(Fault::encoder);
        else if (r.speed > limit || r.speed < -limit) motor_trip(Fault::speed);
        else if (!--timeout) motor_trip(Fault::timeout);
        else if (wheel) {
            duty = pi.step(target, r.speed);
            // rate 为 Q12 计数/ms。最大预测时间 1.5 ms。
            int horizon = ((age + lead_cycles)*64 + 500)/1000;
            int angle = r.angle + ((r.rate*horizon + 2048) >> 12);
            phase = direction * (int((unsigned(angle)*phase_scale + 2048) >> 12) + 16384) - zero;
        } else {
            uint32_t v = field;
            phase = uint16_t(v);
            duty = int(v >> 16)*256;
        }
    }
    if (timeout) foc::modulate(phase, duty);
    else TIM2->CCR1 = TIM2->CCR2 = TIM2->CCR3 = PWM_TOP/2;

    // 清 SR 后第一个更新事件就是零点。方向和入口间隔同时覆盖迟到入口和整拍丢失。
    const unsigned write = DWT->CYCCNT - start + latency;
    if (latency < 0 || write >= window || !(TIM2->CR1 & TIM_CR1_DIR) ||
        (TIM2->SR & TIM_SR_UIF) || (previous && gap > period + window)) {
        ++missed;
        if (running) motor_trip(Fault::deadline);
    } else if (timeout) GPIOA->BSRR = GPIO_BSRR_BS3;

    if (latency > int(lag)) lag = latency;
    if (previous && gap > max_gap) max_gap = gap;
    previous = start;
    if (latency >= 0 && write > max_write) max_write = write;
    if (wheel && timeout) {
        ++pi_count;
        if (duty > peak_pos) peak_pos = duty;
        if (duty < peak_neg) peak_neg = duty;
        if (duty == pi.max_q8 || duty == -pi.max_q8) ++saturated;
    }
    if (++ticks % (hz/1000) == 0 && blink_ms) {
        --blink_ms;
        GPIOB->BSRR = (blink_ms / 125) % 2 ? 1u << 15 : 1u << 31;
    }
    const unsigned elapsed = DWT->CYCCNT - start;
    cycles += elapsed;
    if (wheel && running) {
        if (elapsed > longest_pi) longest_pi = elapsed;
    } else if (elapsed > longest) longest = elapsed;
}

WheelFeedback motor_feedback(unsigned seq)
{
    // CAN 优先级最低。读取期间有 FOC 或 DMA 发布时重读，避免阻塞换相。
    unsigned tick, sample;
    Rotor r;
    int sum, u;
    bool ok, enabled;
    do {
        tick = ticks;
        sample = encoder_stat(0);
        __DMB();
        r = encoder_latest();
        sum = pi.integral();
        u = duty;
        ok = fault == Fault::none && encoder_configured() && DWT->CYCCNT-r.stamp < stale;
        enabled = GPIOA->ODR & GPIO_ODR_ODR3;
        __DMB();
    } while (tick != ticks || sample != encoder_stat(0));
    return {{uint16_t(r.raw | ((seq & 15u)<<12)), int16_t(r.speed*100/65536)},
            wheel_drive(int(int64_t(sum)*100/(1<<20)), u/256, ok, enabled)};
}

void motor_query(unsigned key, uint32_t words[2])
{
    switch (key) {
    case 0: words[0] = ticks; words[1] = encoder_stat(0); break;
    case 1: words[0] = cycles; words[1] = missed; break;
    case 2: words[0] = max_write; words[1] = longest_pi; break;
    case 3: words[0] = lag; words[1] = max_gap; break;
    case 4: words[0] = encoder_stat(1); words[1] = encoder_stat(2); break;
    case 5: words[0] = encoder_stat(3); words[1] = encoder_stat(5); break;
    case 6: armed_trace = 1; break;
    case 7: words[0] = peak_pos; words[1] = -peak_neg; break;
    case 8: words[0] = saturated; words[1] = pi_count; break;
    case 9: words[0] = longest; words[1] = unsigned(fault); break;
    case 10: words[0] = encoder_stat(6); words[1] = encoder_stat(7); break;
    case 11: words[0] = encoder_stat(8); words[1] = encoder_stat(9); break;
    case 15: words[0] = encoder_stat(10); words[1] = encoder_stat(11); break;
    default: encoder_trace(key-16, words);
    }
}
