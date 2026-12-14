#pragma once
#include "leg_control.h"
#include "position_lqi.h"
/* 斜向停车。S1/S5 收到车身上方，S2/S4 两膝支撑，S3 在前、S6 在后。 */
enum { PARK_RAMP=1280, PARK_LEAD=80, PARK_END=PARK_LEAD+PARK_RAMP, PARK_FINISH=PARK_END+180,
       PARK_TRANSFER=PARK_LEAD+PARK_RAMP*2/5, PARK_LAND=PARK_LEAD+PARK_RAMP*3/5 };
static const int parked[4]={-997,1693,1666,-923};

static int extension(const JointCalibration *p,const Sample *s,int j)
{
    int x=offset(s->angle[j+j/2],p->travel[j]);
    return j==1||j==2 ? x : -x;
}

static bool park_step(int tick,bool down,const int origin[4],const JointCalibration *p,
                      const Sample *prev,Sample *r,JointFrame cmd[2],float integral[4])
{
    float t=(tick-PARK_LEAD)/(float)PARK_RAMP;
    float u=smooth(t);
    float rate=(t>0 && t<1 ? 6*t*(1-t)*500/PARK_RAMP : 0)*(down?-1:1);
    /* 两轮绕各自后小腿转动。计入小腿转角后，左右编码器单程约 -4.3、+3.4 rad。 */
    float left=-430*rate*(down?1-origin[1]/1693.f:1)-.09f*prev->duty[0];
    float right=340*rate*(down?1-origin[2]/1666.f:1)-.09f*prev->duty[1];
    r->ref=lroundf(.5f*(left+right));
    r->differential=lroundf(.5f*(right-left));
    /* 抬起初段 S2 已接近饱和。若一侧先离地，让领先侧减力，
     * 用实测膝角差同步两侧，避免把车身继续推向较低的一侧。 */
    float sync=0;
    if(!down){
        int skew=extension(p,prev,1)-extension(p,prev,2);
        sync=.045f*(fmaxf(0,skew-140)+fminf(0,skew+90));
    }
    for(int j=0;j<4;j++){
        int k=j+j/2,sign=j==1||j==2 ? 1:-1;
        int q=extension(p,prev,j);
        bool support=sign==1;
        if(q<(support?-145:-1110) || q>(support?1860:280) || abs(prev->speed[j])>1030)return false;
        float target=origin[j]*(1-u)+(down?parked[j]*u:0);
        float error=target-q;
        float speed=sign*prev->speed[j];
        float peak=support?6.69f:4.20f;
        float effort=.028f*error-.0035f*speed+integral[j];
        if(j==1)effort-=sync;
        if(j==2)effort+=sync;
        if(fabsf(effort)<peak && (!support || !sync))integral[j]+=.00033f*error;
        float v=-sign*effort;
        JointFrame *c=cmd+j/2;
        c->sequence=tick;
        c->phase[j%2]=p->phase[j]-224*sign*q+(v<0?-16384:16384);
        if(j==3)c->phase[j%2]+=s5_correction(prev->angle[k]);
        float envelope=smooth(tick/75.f)*smooth((PARK_FINISH-tick)/100.f);
        c->amplitude[j%2]=lroundf(fminf(peak,fabsf(v))*envelope/.030f);
    }
    return true;
}


static bool park_aligned(const JointCalibration *p,const Sample *s)
{
    for(int j=0;j<4;j++)if(abs(extension(p,s,j)-parked[j])>90)return false;
    return true;
}

/* 只在折腿和起步阶段跟踪相对航向，避免将 MPU6050 的长期偏航漂移带入静止控制。 */
static float park_heading(const Attitude *a)
{
    const float *q=a->q;
    return atan2f(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]));
}

static float park_steer(Sample *r,const Attitude *a,float heading,int k,bool down)
{
    float err=remainderf(park_heading(a)-heading,6.28318531f);
    float mix=smooth((k-220)/180.f)*smooth(((down?PARK_END:PARK_FINISH+200)-k)/200.f);
    r->differential-=lroundf(430*mix*err);
    return err;
}

static void wheel_output(Sample *r,float reference,const WheelHistory *history,bool steering,int *yaw_origin)
{
    r->ref=lroundf(fminf(4000,fmaxf(-4000,100*reference)));
    int gap=4000-abs(r->ref);
    int yaw=history->wheel_sum[0]-history->wheel_sum[1];
    if(steering){
        *yaw_origin=yaw;
        r->differential=fminf(gap,fmaxf(-gap,r->differential));
    }else{
        float delta=(yaw-*yaw_origin)*(100*3.14159265f/4096);
        r->differential=lroundf(fminf(gap,fmaxf(-gap,3*delta)));
    }
}

static bool wheel_feedback(Balance *feedback,WheelHistory *history,PositionLoop *position,
                           const Sample *r,const Attitude *a,bool folding,int elapsed)
{
    int angle[6]={[2]=r->angle[2],[5]=r->angle[5]};
    int speed[6]={[2]=r->wheel[0],[5]=r->wheel[1]};
    const int signs[]={1,1};
    if(!balance_align(feedback,history,r->us,a,angle,speed,signs))return false;
    feedback->reference=position_lqi(position,feedback,a,r->ref*.01f,(Motion){0});
    if(folding){
        float weight=smooth((elapsed-220)/410.f);
        float swing=1.16f*feedback->aligned_speed+26*a->pitch+4.6f*a->rate;
        feedback->reference+=weight*(swing-feedback->reference);
    }
    return true;
}
