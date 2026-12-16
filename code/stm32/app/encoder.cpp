#include "stm32f103x6.h"
#include "encoder.h"

#include "observer.h"

namespace {
servo::Observer observer;
enum class State { recover, reading, stop };
volatile State state = State::recover;
volatile unsigned filter = 3 | (AS5600_FTH << 2);
volatile int active_filter = -1;
volatile uint8_t bytes[3];
volatile unsigned published;
Rotor rotor[2];
volatile unsigned count, errors, longest, changed, magnet, magnitude;
volatile unsigned rejected, timeouts, recoveries, last_bus;
volatile unsigned started;
volatile bool releasing;
volatile bool fresh, require_md;
}

void encoder_configure(int pll, int sf, int fth, bool wheel)
{
    __disable_irq();
    observer.configure(pll);
    filter = sf | (fth << 2);
    require_md = wheel;
    // 轮板上次未检出磁铁时，在下次参数同步时复查。
    if (wheel && !(magnet & 0x20)) active_filter = -1;
    __enable_irq();
}

bool encoder_configured()
{
    // 轮板依赖转子换相。固定磁场关节沿用角度有效性检查，弱磁另报诊断。
    return active_filter == int(filter) && fresh && (!require_md || (magnet & 0x20));
}

#if ENCODER_TRACE
/* 仅在台架请求后记录一小段逐次 DMA 数据，停机后经 CAN 读取。 */
static struct { uint16_t dt, raw; int16_t rate; uint16_t phase; } trace[768];
static volatile uint16_t used;
static volatile bool recording;

void encoder_record() { used = 0; recording = true; }

void encoder_trace(unsigned index, uint32_t words[2])
{
    if (index >= 768) return;
    words[0] = trace[index].dt | ((unsigned)trace[index].raw << 16);
    words[1] = (uint16_t)trace[index].rate | ((unsigned)trace[index].phase << 16);
}

#else
constexpr unsigned used = 0;
void encoder_record() {}
void encoder_trace(unsigned, uint32_t *) {}
#endif

uint32_t encoder_stat(unsigned key)
{
    switch (key) {
    case 0: return count;
    case 1: return errors;
    case 2: return longest;
    case 3: return changed;
    case 5: return used;
    case 6: return magnet;
    case 7: return magnitude;
    case 8: return rejected;
    case 9: return timeouts;
    case 10: return recoveries;
    default: return last_bus;
    }
}

Rotor encoder_latest(void)
{
    unsigned index = published;
    __DMB();
    return rotor[index];
}

static int wait_flag(unsigned flag)
{
    unsigned start = DWT->CYCCNT;
    while (!(I2C1->SR1 & flag))
        if (DWT->CYCCNT - start > 64000) return 0;
    return 1;
}

/* 上电写易失 CONF，最后将读指针停在 RAW ANGLE 高字节。 */
static int configure(unsigned reg, unsigned sf)
{
    unsigned start = DWT->CYCCNT;
    while (I2C1->SR2 & I2C_SR2_BUSY)
        if (DWT->CYCCNT - start > 64000) return 0;
    I2C1->CR1 = I2C_CR1_PE | I2C_CR1_START;
    if (!wait_flag(I2C_SR1_SB)) return 0;
    I2C1->DR = 0x6c;
    if (!wait_flag(I2C_SR1_ADDR)) return 0;
    (void)I2C1->SR2;
    I2C1->DR = reg;
    if (reg == 7) {
        if (!wait_flag(I2C_SR1_TXE)) return 0;
        I2C1->DR = sf;
        if (!wait_flag(I2C_SR1_TXE)) return 0;
        I2C1->DR = 0;
    }
    if (!wait_flag(I2C_SR1_BTF)) return 0;
    I2C1->CR1 |= I2C_CR1_STOP;
    return 1;
}

void encoder_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    GPIOB->BSRR = (1u<<6) | (1u<<7);
    GPIOB->CRL = (GPIOB->CRL & 0xffffff) | 0xff000000;
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    DMA1_Channel7->CPAR = (uintptr_t)&I2C1->DR;
    DMA1_Channel7->CMAR = (uintptr_t)bytes;
    NVIC_SetPriority(DMA1_Channel7_IRQn, 2);
    NVIC_SetPriority(I2C1_EV_IRQn, 1);
    NVIC_SetPriority(I2C1_ER_IRQn, 2);
    NVIC_EnableIRQ(DMA1_Channel7_IRQn);
    NVIC_EnableIRQ(I2C1_EV_IRQn);
    NVIC_EnableIRQ(I2C1_ER_IRQn);
}

// 仅在配置/恢复时读诊断寄存器。正常测角不切换 0x0C 指针。
static bool read_three(unsigned reg)
{
    if (!configure(reg, 0)) return false;
    unsigned start = DWT->CYCCNT;
    while (I2C1->SR2 & I2C_SR2_BUSY)
        if (DWT->CYCCNT - start > 64000) return false;
    DMA1->IFCR = DMA_IFCR_CGIF7;
    DMA1_Channel7->CNDTR = 3;
    DMA1_Channel7->CCR = DMA_CCR_MINC | DMA_CCR_EN;
    I2C1->CR2 = 32 | I2C_CR2_LAST | I2C_CR2_DMAEN;
    I2C1->CR1 = I2C_CR1_PE | I2C_CR1_ACK | I2C_CR1_START;
    if (!wait_flag(I2C_SR1_SB)) return false;
    I2C1->DR = 0x6d;
    if (!wait_flag(I2C_SR1_ADDR)) return false;
    (void)I2C1->SR2;
    while (!(DMA1->ISR & DMA_ISR_TCIF7))
        if (DWT->CYCCNT - start > 64000) return false;
    I2C1->CR1 |= I2C_CR1_STOP;
    DMA1_Channel7->CCR = 0;
    I2C1->CR2 = 32;
    return true;
}

// 读事务被复位打断时，从机可能还在等待时钟。仅在故障恢复时接管 PB6/PB7。
static void clear_bus()
{
    constexpr unsigned scl = 1u<<6, sda = 1u<<7;
    last_bus = ((GPIOB->IDR >> 6) & 3u) | (I2C1->SR2 << 16);
    ++recoveries;
    I2C1->CR1 = 0;
    GPIOB->BSRR = scl | sda;
    GPIOB->CRL = (GPIOB->CRL & 0xffffff) | 0x77000000;
    auto half_cycle = [] {
        unsigned t = DWT->CYCCNT;
        while (DWT->CYCCNT - t < 160) {}
    };
    half_cycle();
    for (int i=0; i<9 && !(GPIOB->IDR & sda); ++i) {
        GPIOB->BRR = scl;
        half_cycle();
        GPIOB->BSRR = scl;
        half_cycle();
    }
    // ES0348 §2.8.7：总线释放后让两条线均翻转，再由 setup 执行 SWRST。
    if ((GPIOB->IDR & (scl | sda)) == (scl | sda)) {
        GPIOB->BRR = sda;
        half_cycle();
        GPIOB->BRR = scl;
        half_cycle();
        GPIOB->BSRR = scl;
        half_cycle();
        GPIOB->BSRR = sda;
        half_cycle();
    }
    GPIOB->CRL = (GPIOB->CRL & 0xffffff) | 0xff000000;
}

static bool setup(unsigned setting)
{
    I2C1->CR2 = 32;
    DMA1_Channel7->CCR = 0;
    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0;
    I2C1->CR2 = 32;
    I2C1->CCR = I2C_CCR_FS | 27;
    I2C1->TRISE = 10;
    I2C1->CR1 = I2C_CR1_PE;
    if (!configure(7, setting) || !read_three(0x0b)) return false;
    unsigned status = bytes[0];
    if (!read_three(0x1a)) return false;
    magnet = status | (unsigned(bytes[0]) << 8);
    magnitude = ((bytes[1] & 15u) << 8) | bytes[2];
    return configure(0x0c, 0);
}

static void abort_read()
{
    I2C1->CR2 = 32;
    DMA1_Channel7->CCR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF7;
    I2C1->SR1 = 0;
    NVIC_ClearPendingIRQ(DMA1_Channel7_IRQn);
    NVIC_ClearPendingIRQ(I2C1_EV_IRQn);
    NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
    ++errors;
    fresh = false;
    state = State::recover;
}

static void start_read()
{
    DMA1->IFCR = DMA_IFCR_CGIF7;
    DMA1_Channel7->CNDTR = 2;
    DMA1_Channel7->CCR = DMA_CCR_MINC | DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_EN;
    // 只等 STOP 的最后几个时钟。异常 BUSY 交回前台超时恢复。
    unsigned start = DWT->CYCCNT;
    while (I2C1->SR2 & I2C_SR2_BUSY) {
        if (DWT->CYCCNT-start >= 128) {
            DMA1_Channel7->CCR = 0;
            return;
        }
    }
    started = DWT->CYCCNT;
    state = State::reading;
    I2C1->CR2 = 32 | I2C_CR2_LAST | I2C_CR2_DMAEN | I2C_CR2_ITEVTEN | I2C_CR2_ITERREN;
    I2C1->CR1 = I2C_CR1_PE | I2C_CR1_ACK | I2C_CR1_START;
}

void encoder_poll()
{
    if (state == State::reading || (state == State::stop && (I2C1->SR2 & I2C_SR2_BUSY))) {
        // DMA 可抢占主循环并更新 started，先取时间戳再读当前时间。
        unsigned since = started;
        if (DWT->CYCCNT - since < 64000) return;
        ++timeouts;
        abort_read();
    }
    if (state == State::recover || active_filter != int(filter)) {
        unsigned setting = filter;
        fresh = false;
        active_filter = -1;
        if (state == State::recover && errors) clear_bus();
        if (!setup(setting)) {
            abort_read();
            return;
        }
        active_filter = setting;
        state = State::stop;
        started = DWT->CYCCNT;
        return;
    }
    if (state == State::stop) start_read();
}

extern "C" void I2C1_EV_IRQHandler(void)
{
    unsigned sr = I2C1->SR1;
    if (sr & I2C_SR1_SB) I2C1->DR = 0x6d;
    if (sr & I2C_SR1_ADDR) {
        (void)I2C1->SR2;
        I2C1->CR2 &= ~I2C_CR2_ITEVTEN;
    }
}

extern "C" void I2C1_ER_IRQHandler(void)
{
    abort_read();
}

extern "C" void DMA1_Channel7_IRQHandler()
{
    unsigned now = DWT->CYCCNT;
    if ((DMA1->ISR & (DMA_ISR_TEIF7 | DMA_ISR_TCIF7)) != DMA_ISR_TCIF7 ||
        (I2C1->SR1 & (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR)))
        return abort_read();
    I2C1->CR1 |= I2C_CR1_STOP;
    DMA1_Channel7->CCR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF7;
    state = State::stop;
    int raw = ((bytes[0] & 15) << 8) | bytes[1];
    Rotor r = rotor[published];
    unsigned delta = now - r.stamp;
    int jump = ((raw - int(r.raw) + 2048) & 4095) - 2048;
    // 超时恰好跨在两个 FOC 采样点之间时，也要留出一整帧无效期供 TIM2 断驱。
    bool tracking = fresh;
    if (tracking && delta >= servo::stale) {
        fresh = false;
        ++errors;
        return;
    }
    if (tracking && !servo::plausible(jump, delta)) {
        ++errors;
        ++rejected;
        return;
    }
    // 让下一帧传输与 PLL 重叠。SB/ADDR 优先级高于 DMA，避免地址阶段伸长。
    if (!releasing && active_filter == int(filter))
        start_read();
    if (!tracking) {
        observer.reset(r, raw);
    } else {
        observer.update(r, raw, delta);
        if (delta > longest) longest = delta;
        if (jump) ++changed;
    }
    r.speed = int((int64_t(r.rate)*25133 + 512) >> 10);
    r.raw = raw;
    r.stamp = now;
    unsigned next = published ^ 1;
    rotor[next] = r;
    __DMB();
    published = next;
    fresh = true;
    ++count;
#if ENCODER_TRACE
    unsigned i = used;
    if (recording) {
        trace[i].dt = delta;
        trace[i].raw = raw;
        trace[i].rate = r.rate >> 3; /* Q9，覆盖 ±98 rad/s */
        trace[i].phase = r.angle >> 8;
        used = i + 1;
        if (i == 767) recording = false;
    }
#endif
}

/* 应用更新前等待 DMA 收尾，恢复 v1.0.0 所用的上电滤波设置。 */
void encoder_release(void)
{
    releasing = true;
    unsigned start = DWT->CYCCNT;
    while (state == State::reading && DWT->CYCCNT-start < 64000) {}
    I2C1->CR2 = 32;
    DMA1_Channel7->CCR = 0;
    configure(7, 0);
    configure(0x0c, 0);
    start = DWT->CYCCNT;
    while ((I2C1->SR2 & I2C_SR2_BUSY) && DWT->CYCCNT-start < 64000) {}
}
