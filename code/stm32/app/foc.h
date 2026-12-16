#pragma once
#include <stdint.h>

constexpr int PWM_TOP = 1600;
constexpr int MOD_LIMIT = 923; // floor(1600/sqrt(3))

namespace foc {
// 一周 768 段，三相共用插值系数，相移恰好 256 段。表尾延长 2/3 周消除取模。
struct SineTable {
    int16_t value[1281]{};

    constexpr SineTable()
    {
        for (int i = 0; i <= 1280; ++i) {
            int j = i % 384;
            double x = (j <= 192 ? j : 384-j) * (3.141592653589793 / 384);
            double y = x, term = x;
            for (int k = 2; k <= 12; k += 2) {
                term *= -x*x/(k*(k+1));
                y += term;
            }
            int q = int(y*32768 + .5);
            if (q > 32767) q = 32767;
            value[i] = (i/384 & 1) ? -q : q;
        }
    }
};
inline constexpr SineTable sine{};

inline int voltage(const int16_t *p, int frac, int duty)
{
    int s = p[0]*256 + (p[1]-p[0])*frac; // Q23
    return int((int64_t(s)*duty + (1<<22)) >> 23);
}

// Q8 余数跨周期累积，保留不足一个 PWM 计数的线电压。
inline int compare(int voltage, int &fraction)
{
    int sum = voltage + fraction;
    fraction = sum & 255;
    return PWM_TOP/2 + (sum >> 8);
}

inline void modulate(uint16_t phase, int duty)
{
    static int residual[3];
    const unsigned index = phase * 3;
    const int16_t *p = sine.value + (index >> 8);
    const int frac = index & 255;
    int a = voltage(p, frac, duty);
    int b = voltage(p+512, frac, duty);
    int c = voltage(p+256, frac, duty);
    int hi = a > b ? a : b, lo = a < b ? a : b;
    int center = ((c > hi ? c : hi) + (c < lo ? c : lo)) >> 1;
    int x = compare(a-center, residual[0]);
    int y = compare(b-center, residual[1]);
    int z = compare(c-center, residual[2]);
    TIM2->CCR1 = x;
    TIM2->CCR2 = y;
    TIM2->CCR3 = z;
}
}
