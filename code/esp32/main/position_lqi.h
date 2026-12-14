#pragma once
#include <math.h>
#include "balance.h"

/* 500 Hz，轮角与俯仰单位 rad。增益对应 settle_lqi.m 第 163 组。 */
enum { IDLE_FILTER_MS=8, IDLE_INTEGRAL_PCT=100 };
typedef struct { float mm, theta, omega, pitch, rate; } Motion;
typedef struct {
    float origin, integral;
#ifdef STAND_RECOVER
    unsigned filter_ms,integral_pct;
#endif
#if defined(STAND_VMC_LQI) || defined(ROBOT_CONTROL)
    float extension, blend;
#endif
} PositionLoop;
static float position_lqi(PositionLoop *c,const Balance *b,const Attitude *a,float previous,Motion m)
{
    /* 由初始虚拟位置定位，不指定静止俯仰。低频负载由第六状态消除。 */
    if(b->evaluations==1)c->origin=b->aligned_angle+a->pitch/.325f;
    float theta=b->aligned_angle-c->origin-m.theta;
    float w=b->aligned_speed-m.omega, p=a->pitch-m.pitch, q=a->rate-m.rate;
    float u=m.omega+5.548154f*theta+2.782816f*w+73.606805f*p+9.485124f*q
            -0.044789f*(previous-m.omega)+8.745432f*c->integral;
#if defined(STAND_VMC_LQI) || defined(ROBOT_CONTROL)
    /* 大倾角起步用 MATLAB 第 12 组，减小首次回摆。1~4 秒平滑过渡到第 163 组。 */
    if(b->evaluations<2000){
        float start=m.omega+3.401631f*theta+2.841150f*w+72.930793f*p+9.448599f*q
                   -.038089f*(previous-m.omega)+3.102002f*c->integral;
        float t=b->evaluations<500 ? 0 : (b->evaluations-500)/1500.f;
        u=start+(u-start)*t*t*(3-2*t);
    }else{
        /* 实测伸长 6~28 mm 时平滑切换到 vmc_height.m 第 7 组。
         * 重算积分状态使两组增益切换不产生额外轮速阶跃。 */
        float x=fminf(1,fmaxf(0,(c->extension-.006f)/.022f));
        float blend=x*x*(3-2*x);
        float high=m.omega+2.294613f*theta+2.127344f*w+89.478784f*p+11.999146f*q
                  -.037429f*(previous-m.omega)+2.194510f*c->integral;
        float ki=8.745432f+blend*(2.194510f-8.745432f);
        c->integral+=(c->blend-blend)*(high-u)/ki;
        u+=c->blend*(high-u);
        c->blend=blend;
    }
#endif
    float scale=1;
#if defined(ROBOT_CONTROL) || defined(STAND_MANUAL_REAR) && !defined(STAND_SETTLE) && !defined(STAND_ONCE)
    /* 每 2 ms 用上一拍实际指令平滑低位输出，积分仅调累加速度，切换不重置位置。 */
    if(b->evaluations>=2000){
        float low=1;
#if defined(STAND_VMC_LQI) || defined(ROBOT_CONTROL)
        low-=c->blend;
#endif
        float tau=IDLE_FILTER_MS,percent=IDLE_INTEGRAL_PCT;
#ifdef STAND_RECOVER
        tau=c->filter_ms;
        percent=c->integral_pct;
#endif
        u=previous+(u-previous)*(2/(2+tau*low));
        scale+=low*(percent*.01f-1);
    }
#endif
    c->integral+=.002f*scale*(theta+p);
    return u;
}
