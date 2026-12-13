#include "stm32f103x6.h"
#include "encoder.h"

/* AS5600，PB6/PB7 开漏。 */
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

int encoder_angle(uint8_t *status)
{
    start(); write8(0x6c); write8(0x0b);
    start(); write8(0x6d);
    *status = read8(0);
    int hi = read8(0);
    int lo = read8(1);
    line(SDA, 0); line(SCL, 1); line(SDA, 1);
    return hi * 256 + lo;
}

void encoder_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    GPIOB->BSRR = SCL | SDA;
    GPIOB->CRL = (GPIOB->CRL & 0x00ffffff) | 0x66000000;
}
