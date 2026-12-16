#pragma once
#include "leg_control.h"

typedef struct {
    float pitch_i,roll_i,trim,diff,angle,speed,weight;
    float skew,lift,trimRate,trimSlow,assist;
} Level;

// 上层约束分配前的共摆、差摆、公共高度、差高（以半轮距归一化）。
typedef struct { float swing,skew,lift,roll,anticipation; } LegTargets;

static inline float symmetric(float value,float bound)
{
    return fmaxf(-bound,fminf(bound,value));
}

static inline void level_step(Level *l,const Attitude *a,bool enabled,float step,float moving,
                              const LegTargets *target)
{
    float room=smooth((step-.005f)/.010f)*smooth((.075f-step)/.013f);
    l->weight+=symmetric((enabled?room:0)-l->weight,.004f);
    float w=l->weight;
    float middle=fmaxf(0,fminf(1,fminf((step-.015f)/.015f,(.060f-step)/.016f)));
    float limit=w*(.11f+.13f*middle);
    float trim=w*(target->swing+target->anticipation),roll=w*target->roll;
    if(!enabled || room<=0){
        l->pitch_i=l->roll_i=0;
    }else{
        if(fabsf(trim)<limit || a->pitch*trim>0)
            l->pitch_i=symmetric(l->pitch_i+.002f*w*a->pitch,limit/2.414f);
        if(fabsf(roll)<.0055f/.092f || a->roll*roll<0)
            l->roll_i=symmetric(l->roll_i+.002f*w*a->roll,w*.062f/2.4f);
    }
    // 只规划关节参考，保留摆角和伸缩的行程包络，轮速不经过这里。
    // 共摆前馈与原调平共用行程和限速。升降时为轴向运动保留速度余量。
    float dynamic=w*fminf(1,fabsf(target->anticipation)*170)*(1-.5f*moving);
    float delta=symmetric((.025f+.007f*dynamic)*(symmetric(trim,limit)-l->trim),
                          .00044f+.00050f*dynamic);
    l->trim+=delta;
    // 只对主动预摆补偿。快速项跟随关节，慢速项估计已进入摆速反馈的部分。
    l->trimRate+=.08f*(500*delta-l->trimRate);
    l->trimSlow+=.025f*(l->trimRate-l->trimSlow);
    l->assist=fmaxf(fminf(1,fabsf(target->anticipation)*125),l->assist-.004f);
    float left=fmaxf(0,limit-fabsf(l->trim));
    l->skew=symmetric(w*target->skew,fminf(left,.012f));
    float diff=.092f*(roll-w*moving*(.29f*a->roll+.010f*a->roll_rate));
    l->diff+=symmetric((.05f-.028f*moving)*(symmetric(diff,.0055f*w)-l->diff),.00004f);
    l->lift=symmetric(w*target->lift,fminf(.0015f,fmaxf(0,fminf(step,.075f-step)-fabsf(l->diff))));
}

static inline void level_feedback(Level *l,const LegState legs[2])
{
    float angle=.5f*((legs[0].angle-legs[0].angle0)+(legs[1].angle-legs[1].angle0));
    float delta=.1f*(angle-l->angle);
    l->angle+=delta;
    l->speed+=.05f*(500*delta-l->speed);
}
