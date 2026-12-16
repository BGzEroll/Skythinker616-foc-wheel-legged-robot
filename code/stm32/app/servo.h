#pragma once
#include "params.h"

namespace servo {
constexpr int hz = 20000;
constexpr int period = 64000000 / hz;
constexpr int window = 1280;
constexpr unsigned stale = 32000; // 0.5 ms

constexpr int limit(int x, int max)
{
    return x > max ? max : x < -max ? -max : x;
}

// 输入 Q16 rad/s。积分采用 Q20 计数，保留长时间小误差；输出 Q8。
class VelocityPI {
    int kp, ki, slew, imax, sum;
    static constexpr int scale = 1 << 20;
    static constexpr int per_tick(int value)
    {
        static_assert(hz % 32 == 0);
        return (value*(scale/32) + hz/64) / (hz/32);
    }

public:
    int max_q8;

    void configure(const int32_t *v)
    {
        kp = v[P_KP];
        ki = per_tick(v[P_KI]);
        // delta_milli 为每毫秒千分之一个计数，数值等于计数/秒。
        slew = per_tick(v[P_DELTA]);
        imax = v[P_IMAX]*scale;
        max_q8 = v[P_UMAX]*256;
        reset();
    }

    void reset() { sum = 0; }
    int integral() const { return sum; }

    int step(int error)
    {
        const int delta = limit((int)((int64_t(error)*ki + 32768) >> 16), slew);
        const int candidate = limit(sum + delta, imax);
        const int u = (kp*error + ((candidate + 8) >> 4) + 128) >> 8;
        // 超限时只允许向退出饱和的方向积分。
        if ((u <= max_q8 || delta < 0) && (u >= -max_q8 || delta > 0))
            sum = candidate;
        return limit(u, max_q8);
    }
};
}
