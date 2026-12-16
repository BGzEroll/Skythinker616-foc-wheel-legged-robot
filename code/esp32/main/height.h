#pragma once
#include "level.h"
/* 高度是相对于本次低位的伸长量。升降中修改的目标在本段末尾生效，
 * 无需回到零位重标定。回零后才逐渐卸掉四关节输出。 */
typedef struct {
    LegState legs[2];
    Level level;
    int age, from, to, tick, ramp, release;
    float extension[2],step,velocity;
} Height;

static inline bool height_step(Height *h,int target,const JointCalibration *p,const Sample *prev,
                        ControlFrame cmd[2],PositionLoop *position,
                        const Attitude *a,bool enabled,const LegTargets *target_legs)
{
    if(!target && !h->age)return true;
    if(!h->release && h->tick==h->ramp && h->to!=target){
        h->from=h->to;
        h->to=target;
        h->ramp=281+38*abs(h->to-h->from);
        h->tick=0;
    }
    int k=h->age++;
    if(k>=LEG_SETTLE && h->tick<h->ramp)h->tick++;
    float t=(float)h->tick/h->ramp;
    float step=.001f*(h->from+(h->to-h->from)*t*t*t*(10+t*(6*t-15)));
    float velocity=.5f*(h->to-h->from)*30*t*t*(1-t)*(1-t)/h->ramp;
    if(!h->to && h->tick==h->ramp)h->release++;
    float envelope=smooth((k-60)*.01f)*smooth((LEG_SETTLE-h->release)/100.f);
    float moving=smooth(fabsf(velocity)/.018f);
    level_step(&h->level,a,enabled,step,moving,target_legs);
    h->step=step; h->velocity=velocity;
    for(int j=0;j<2;j++){
        LegState *leg=h->legs+j;
        float blend=smooth((leg->length-leg->length0-.006f)/.022f);
        float travel=moving*h->level.weight;
        leg->tuning=(LegGains){1.30f-.24f*travel,1.05f-.12f*travel,1+(.45f-.15f*travel)*blend,1,1.2f,2};
        leg->velocity_mix=.45f*moving;
        leg->trim=h->level.trim+(j?1:-1)*h->level.skew;
        float length=step+h->level.lift+(j?1:-1)*h->level.diff;
        int mv[2];
        if(!leg_output(leg,j,p,prev,k,length,velocity,envelope,mv,cmd+j))return false;
        h->extension[j]=leg->length-leg->length0;
    }
    if(h->release==LEG_SETTLE)*h=(Height){0};
    position->extension=.5f*(h->extension[0]+h->extension[1]);
    level_feedback(&h->level,h->legs,position);
    return true;
}
