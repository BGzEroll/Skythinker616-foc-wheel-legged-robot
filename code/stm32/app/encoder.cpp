#include "stm32f103x6.h"
#include "encoder.h"

/* 二阶 PLL 的两个增益，时间单位为 ms，系数采用 Q12。 */
static int pll_p=3686, pll_i=829;
static volatile unsigned filter=3 | (AS5600_FTH << 2);
static volatile int active_filter=-1;

void encoder_configure(int pll, int sf, int fth)
{
    pll_p=(2*pll*4096+500)/1000;
    pll_i=(pll*pll*4096+500000)/1000000;
    filter=sf | (fth << 2);
}

int encoder_configured(void) { return active_filter==(int)filter; }
static volatile uint8_t bytes[2];
static volatile unsigned busy, published;
static Rotor rotor[2];
static volatile unsigned count, errors, longest, changed;
static unsigned started;

/* 仅在台架请求后记录一小段逐次 DMA 数据，停机后经 CAN 读取。 */
static struct { uint16_t dt, raw; int16_t rate; uint16_t phase; } trace[768];
static volatile unsigned used = 768;

void encoder_record(void) { used = 0; }

void encoder_trace(unsigned index, uint32_t words[2])
{
    if (index >= 768) return;
    words[0] = trace[index].dt | ((unsigned)trace[index].raw << 16);
    words[1] = (uint16_t)trace[index].rate | ((unsigned)trace[index].phase << 16);
}

uint32_t encoder_stat(unsigned key)
{
    switch (key) {
    case 0: return count;
    case 1: return errors;
    case 2: return longest;
    case 3: return changed;
    default: return used;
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
    NVIC_SetPriority(DMA1_Channel7_IRQn, 1);
    NVIC_SetPriority(I2C1_EV_IRQn, 1);
    NVIC_SetPriority(I2C1_ER_IRQn, 1);
    NVIC_EnableIRQ(DMA1_Channel7_IRQn);
    NVIC_EnableIRQ(I2C1_EV_IRQn);
    NVIC_EnableIRQ(I2C1_ER_IRQn);
    busy = 2;
}

void encoder_poll(void)
{
    unsigned now = DWT->CYCCNT;
    if (busy == 1 && now - started < 64000) return;
    if (busy || !encoder_configured()) {
        unsigned setting=filter;
        active_filter=-1;
        I2C1->CR2 = 32;
        DMA1_Channel7->CCR = 0;
        I2C1->CR1 = I2C_CR1_SWRST;
        I2C1->CR1 = 0;
        I2C1->CR2 = 32;
        I2C1->CCR = I2C_CCR_FS | 27; /* PCLK1 / 81 */
        I2C1->TRISE = 10;
        I2C1->CR1 = I2C_CR1_PE;
        if (!configure(7, setting) || !configure(0x0c, 0)) {
            ++errors;
            return;
        }
        active_filter=setting;
        busy = 0;
    }
    if (I2C1->SR2 & I2C_SR2_BUSY) return;
    started = DWT->CYCCNT;
    busy = 1;
    DMA1->IFCR = DMA_IFCR_CTCIF7 | DMA_IFCR_CTEIF7 | DMA_IFCR_CHTIF7;
    DMA1_Channel7->CNDTR = 2;
    DMA1_Channel7->CCR = DMA_CCR_MINC | DMA_CCR_TCIE | DMA_CCR_EN;
    I2C1->CR2 = 32 | I2C_CR2_LAST | I2C_CR2_DMAEN | I2C_CR2_ITEVTEN | I2C_CR2_ITERREN;
    I2C1->CR1 = I2C_CR1_PE | I2C_CR1_ACK | I2C_CR1_START;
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
    I2C1->CR2 = 32;
    I2C1->SR1 = 0;
    ++errors;
    busy = 2;
}

extern "C" void DMA1_Channel7_IRQHandler(void)
{
    unsigned now = DWT->CYCCNT;
    I2C1->CR1 |= I2C_CR1_STOP;
    DMA1_Channel7->CCR = 0;
    DMA1->IFCR = DMA_IFCR_CTCIF7;
    busy = 0;
    /* 两块板设置 SF=11 后高字节的保留位 bit7 会置位。 */
    unsigned raw = ((bytes[0] & 15u) << 8) | bytes[1];
    Rotor r = rotor[published];
    unsigned delta = now - r.stamp;
    int jump = ((raw - r.raw + 2048) & 4095) - 2048;
    if (count && delta < 32000 && (jump < -8 || jump > 8)) {
        ++errors;
        return;
    }
    if (!count || delta >= 32000) {
        r.angle = raw << 12;
        r.rate = 0;
    } else {
        /* 按 DMA 实际间隔更新。 */
        int dt = (delta * 64 + 500) / 1000; /* ms, Q12 */
        int pred = r.angle + ((r.rate * dt) >> 12);
        int e = ((int)(raw << 12) - pred + (1<<23)) & 0xffffff;
        e -= 1<<23;
        int de = (int)(((int64_t)e * dt) >> 12);
        r.angle = (pred + ((de * pll_p) >> 12)) & 0xffffff;
        r.rate = __SSAT(r.rate + ((de * pll_i) >> 12), 19);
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
    ++count;
    unsigned i = used;
    if (i < 768) {
        trace[i].dt = delta;
        trace[i].raw = raw;
        trace[i].rate = r.rate >> 3; /* Q9，覆盖 ±98 rad/s */
        trace[i].phase = r.angle >> 8;
        used = i + 1;
    }
}

/* 应用更新前等待 DMA 收尾，恢复 v1.0.0 所用的上电滤波设置。 */
void encoder_release(void)
{
    unsigned start = DWT->CYCCNT;
    while (busy == 1 && DWT->CYCCNT-start < 64000) {}
    I2C1->CR2 = 32;
    DMA1_Channel7->CCR = 0;
    configure(7, 0);
    configure(0x0c, 0);
    start = DWT->CYCCNT;
    while ((I2C1->SR2 & I2C_SR2_BUSY) && DWT->CYCCNT-start < 64000) {}
}
