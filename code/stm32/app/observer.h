#pragma once
#include <stdint.h>
#include "encoder.h"
#include "servo.h"

namespace servo {
// 50 rad/s 对应 0.0326 计数/µs。另留 6 计数给量化、内部更新间隔和磁噪声。
constexpr bool plausible(int jump, unsigned cycles)
{
    int tolerance = 6 + int((cycles + 1919) / 1920);
    return jump >= -tolerance && jump <= tolerance;
}

// 时间单位 ms，角度 Q12 计数，速度 Q12 计数/ms。保留有符号余数，避免静止时每次右移向下取整。
class Observer {
    int p = 3686, i = 829;
    int remainder = 0;

public:
    void configure(int pll)
    {
        p = (2*pll*4096 + 500)/1000;
        i = (pll*pll*4096 + 500000)/1000000;
    }

    void reset(Rotor &r, int raw)
    {
        r.angle = raw*4096;
        r.rate = remainder = 0;
    }

    void update(Rotor &r, int raw, unsigned cycles)
    {
        int dt = (cycles*64 + 500)/1000;
        int pred = r.angle + ((r.rate*dt + 2048) >> 12);
        int error = ((raw*4096 - pred + (1<<23)) & 0xffffff) - (1<<23);
        int de = int((int64_t(error)*dt + 2048) >> 12);
        r.angle = (pred + int((int64_t(de)*p + 2048) >> 12)) & 0xffffff;
        int64_t correction = int64_t(de)*i + remainder;
        int step = int((correction + 2048) >> 12);
        remainder = int(correction - int64_t(step)*4096);
        r.rate = limit(r.rate + step, 262143);
    }
};
}
