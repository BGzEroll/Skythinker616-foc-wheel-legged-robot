#pragma once
#include <math.h>
#include "esp_timer.h"
#include "can.h"

enum { N = 3500, PERIOD_US = 2000 };
typedef struct {
    unsigned us;
    int16_t ref;
    uint16_t latency;
    WheelFeedback fb;
} Row;

/* 架空分级测试。平台间阶跃不超过 10 rad/s。末尾从静止给单帧指令，
 * 每次间隔 300 ms，测试调制峰值，不持续请求最高轮速。 */
static int bus_reference(int i)
{
    int t=i%1750, sign=i<1750 ? 1 : -1;
    int ref=0;
    if (t>=100 && t<200) ref=200;
    if (t>=200 && t<350) ref=600;
    if (t>=350 && t<500) ref=1400;
    if (t>=500 && t<750) ref=2400;
    if (t>=750 && t<1150) ref=(1150-t)*6;
    if (t==1250) ref=1200;
    if (t==1400) ref=2000;
    if (t==1550) ref=3000;
    return sign*ref;
}

static int reference(int i, bool cruise)
{
    if (cruise) {
        /* 保持相同电压上限，单向 3.5 s，含正反转之间的停顿。 */
        int t=i%1750, sign=i<1750 ? 1 : -1;
        if (t<100) return 0;
        if (t<469) return sign*(t-100)*2;
        if (t<869) return sign*738;
        if (t<1000) return sign*(738+(t-869)*2);
        if (t<1200) return sign*1000;
        if (t<1700) return sign*(1700-t)*2;
        return 0;
    }
    /* 前 3 s 用于辨识，后 4 s 独立验证 1~20 Hz 正弦扫频。 */
    static const int steps[] = {0,200,400,0,-200,-400,0,50,-50,300,-300,0};
    if (i < 1500) return steps[i/125];
    float t = (i - 1500) * .002f;
    return lroundf(180 * sinf(6.2831853f * (t + 2.375f*t*t)));
}

static bool exchange(int k, int i, bool enable, Row *row)
{
    ControlFrame frame[2] = {0};
    frame[0].sequence=frame[1].sequence=i;
    frame[k].flags = WHEEL_SPEED | (enable ? CONTROL_ENABLE : 0);
    frame[k].wheel = row->ref;
    unsigned start = esp_timer_get_time();
    row->us = start;
    if (!can_send(CONTROL_A, frame, 8) || !can_send(CONTROL_B, frame+1, 8)) return false;
    Frame f;
    while ((unsigned)esp_timer_get_time() - start < PERIOD_US && can_receive(&f,PERIOD_US)) {
        if (f.id != FEEDBACK_BASE+2+3*k || f.len != 8 || f.data[1]>>4 != (i&15)) continue;
        memcpy(&row->fb,f.data,8);
        row->latency = f.stamp - start;
        return true;
    }
    return false;
}
