#pragma once
#include "encoder.h"
#include "joint_phase.h"
#include "motors.h"
#include "params.h"

namespace foc {
// 电角一圈 65536，编码器一圈 4096。offset 包含正 Uq 的 90° 相移。
struct Commutation {
    int scale, direction, offset;
    bool compensate_s5;

    static Commutation wheel(const int32_t *v)
    {
        return {v[P_POLES]*16, v[P_DIR], v[P_DIR]*16384 - v[P_ZERO], false};
    }

    static Commutation joint(unsigned slot)
    {
        // S1、S2、S4、S5 在各自低位参考点的 d 轴相位，正电角对应编码器递减。
        constexpr uint16_t phase[] = {65354, 38047, 37865, 31676};
        constexpr int step = 14*16;
        unsigned j = slot-1-slot/3;
        return {step, -1, phase[j] + step*joints.travel[j] + 16384, slot==5};
    }

    uint16_t phase(int angle_q12) const
    {
        // 只取乘积的第 12～27 位。无符号回绕同时处理跨零预测。
        unsigned angle = unsigned(angle_q12);
        int electrical = int((angle*scale + 2048) >> 12);
        return direction*electrical + offset + (compensate_s5 ? s5_correction(angle) : 0);
    }
};

// 64 MHz，时间转换至 Q12 ms。轮板继续使用参数中的总提前量。
inline int predict(const Rotor &r, unsigned cycles)
{
    int horizon = (cycles*64 + 500)/1000;
    return r.angle + ((r.rate*horizon + 2048) >> 12);
}
}
