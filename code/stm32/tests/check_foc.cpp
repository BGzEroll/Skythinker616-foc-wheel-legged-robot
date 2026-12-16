#include <assert.h>
#include <initializer_list>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
static struct { int CCR1, CCR2, CCR3; } compare_regs;
#define TIM2 (&compare_regs)
#include "../app/foc.h"
#include "../app/commutation.h"
#include "../app/observer.h"
#include "../app/frames.h"
#include "../../common/can_protocol.h"

int main(void)
{
    static_assert(sizeof(WheelFeedback) == 8, "CAN DLC");
    for (int i=-MOD_LIMIT*100; i<=MOD_LIMIT*100; ++i) {
        uint32_t d = wheel_drive(i, i/100, i&1, (i>>1)&1);
        if (wheel_integral(d) != i || wheel_duty(d) != i/100 ||
            wheel_status(d) != ((i&1) | ((i&2)<<6))) return 1;
    }
    // v1.6.1 逐点计算的正 Uq 电角（CAN 高字节取整前），含 S5 原补偿表。
    const uint32_t expected[] = {0x22a0c8ad,0xea87605f,0x6666bfcf,0x6c9cd31e};
    for (unsigned j=0;j<4;++j) {
        auto map = foc::Commutation::joint(1+j+j/2);
        uint16_t phases[4096];
        for (int a=0;a<4096;++a) {
            phases[a]=map.phase(a*4096);
            assert(map.phase((a-4096)*4096)==phases[a]);
            int u=foc::voltage(foc::sine.value+(phases[a]*3>>8), (phases[a]*3)&255, -892*256);
            unsigned neg=uint16_t(phases[a]+32768)*3;
            assert(u==foc::voltage(foc::sine.value+(neg>>8),neg&255,892*256));
        }
        assert(can_crc32(phases,sizeof phases)==expected[j]);
    }
    assert(servo::paired_flags(JOINT_UQ,JOINT_UQ) && servo::paired_flags(UQ_BALANCE,UQ_BALANCE));
    assert(!servo::paired_flags(UQ_BALANCE,VMC_BALANCE) && !servo::paired_flags(JOINT_FIELD,JOINT_UQ));
    servo::ControlPair pair;
    pair.first(0, 0x47ff0000, 0xfffffff0);
    assert(pair.accept(0x47ff0000, 1000, false)); // DWT 回绕
    pair.first(0, 0x47000000, 1100);
    assert(pair.accept(0x47000000, 1300, true)); // 帧号回绕
    pair.first(0, 0x47000000, 1300);
    assert(!pair.accept(0x47000000, 1500, true));
    pair.first(0, 0x47010000, 2000);
    assert(!pair.accept(0x43010000, 3000, true));
    pair.first(0, 0x47010000, 2000);
    assert(!pair.accept(0x47010000, 66000, true));
    assert(servo::paired_flags(3,0) && servo::paired_flags(0,3));

    assert(!servo::plausible(16, 4800) && servo::plausible(16, 24000));
    servo::Observer observer;
    Rotor rotor{};
    observer.reset(rotor, 4095);
    for (int n=0; n<1000; ++n) observer.update(rotor, 0, 4800);
    assert(abs(rotor.rate) < 20);
    for (int n=1; n<=1000; ++n) observer.update(rotor, n, 5000);
    assert(abs(rotor.rate-52429) < 30); // 5000 cycles = 320/4096 ms

    servo::VelocityPI pi;
    Params p{};
    p.v[P_KP] = 38;
    p.v[P_KI] = 1200;
    p.v[P_DELTA] = 1000;
    p.v[P_IMAX] = p.v[P_UMAX] = MOD_LIMIT;
    pi.configure(p.v);
    for (int sign : {1, -1}) {
        pi.reset();
        for (int i=0; i<servo::hz/1000; ++i) pi.step(sign*65536, 0);
        assert(abs(pi.integral() - sign*(1<<20)) <= 10);
        int before = pi.integral();
        assert(pi.step(sign*40*65536, -sign*50*65536) == sign*MOD_LIMIT*256);
        assert(pi.integral() == before);
        pi.step(-sign*655, 0);
        assert(abs(pi.integral()) < abs(before));
    }
    double worst = 0;
    int low=PWM_TOP, high=0;
    for (unsigned p = 0; p < 65536; ++p) {
        double x = 6.283185307179586*p/65536;
        double ab = sin(x) - sin(x - 2.094395102393195);
        double bc = sin(x - 2.094395102393195) - sin(x + 2.094395102393195);
        for (int duty = -MOD_LIMIT; duty <= MOD_LIMIT; duty += MOD_LIMIT) {
            int a = 0, b = 0, c = 0;
            for (int i = 0; i < 256; ++i) {
                foc::modulate(p, duty*256);
                a += TIM2->CCR1; b += TIM2->CCR2; c += TIM2->CCR3;
                int ccr[] = {TIM2->CCR1,TIM2->CCR2,TIM2->CCR3};
                for (int j=0;j<3;++j) {
                    if (ccr[j]<low) low=ccr[j];
                    if (ccr[j]>high) high=ccr[j];
                }
            }
            worst = fmax(worst, fabs((a-b)/256.0 - duty*ab));
            worst = fmax(worst, fabs((b-c)/256.0 - duty*bc));
        }
    }
    printf("max mean line error = %.6f PWM counts\n", worst);
    printf("CCR range = %d .. %d\n",low,high);
    return worst > .04 || low<0 || high>PWM_TOP;
}
