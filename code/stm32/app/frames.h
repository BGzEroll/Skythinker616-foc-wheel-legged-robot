#pragma once
#include "can_protocol.h"

namespace servo {
constexpr bool paired_flags(unsigned a, unsigned b)
{
    // 架空单轮实验允许另一侧独立禁用。关节和联合模式必须同拍同格式。
    if (a == JOINT_UQ || a == UQ_BALANCE || a == JOINT_FIELD || a == FIXED_BALANCE || a == VMC_BALANCE) return a == b;
    return (a == 0 || a == WHEEL_SPEED || a == (WHEEL_SPEED|CONTROL_ENABLE)) &&
           (b == 0 || b == WHEEL_SPEED || b == (WHEEL_SPEED|CONTROL_ENABLE));
}

class ControlPair {
    unsigned stamp = 0;
    uint16_t seq = 256;
    uint8_t last = 0;

public:
    uint32_t control = 0, joints = 0;
    void reset() { seq = 256; }

    void first(uint32_t low, uint32_t high, unsigned now)
    {
        joints = low;
        control = high;
        seq = uint8_t(high >> 16);
        stamp = now;
    }

    bool accept(uint32_t high, unsigned now, bool driving)
    {
        uint8_t id = high >> 16;
        bool match = seq == id;
        reset();
        if (!match || now - stamp >= 64000 || !paired_flags(control >> 24, high >> 24))
            return false;
        // 12 ms 看门狗内允许丢帧，停机后可从任意序号重新开始。
        uint8_t advance = id - last;
        if (driving && (!advance || advance > 6)) return false;
        last = id;
        return true;
    }
};
}
