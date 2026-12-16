#pragma once
#include "leg_control.h"
#include "position_lqi.h"

typedef struct {
    float pitch_i,roll_i,trim,diff,angle,speed,weight;
} Level;

static inline float symmetric(float value,float bound)
{
    return fmaxf(-bound,fminf(bound,value));
}

/* coordinated.m 的联合反馈约简。公共摆角改变轮轴相对车身的位置，
 * 左右腿等量反向伸缩消除横滚。端点留出差动和摆动行程。 */
static void level_step(Level *l,const Attitude *a,bool enabled,float step,float moving)
{
    float room=smooth((step-.005f)/.010f)*smooth((.075f-step)/.013f);
    l->weight+=symmetric((enabled?room:0)-l->weight,.004f);
    float w=l->weight;
    /* 按五连杆行程和 CAD 干涉扫描结果，中段可用较大的前后摆幅。 */
    float middle=fminf((step-.015f)/.015f,(.060f-step)/.016f);
    float limit=w*(.11f+.13f*fminf(1,fmaxf(0,middle)));
    l->pitch_i=symmetric(l->pitch_i+.002f*a->pitch,limit/2.414f);
    float trim=symmetric(w*(-.49f*a->pitch+.009f*a->rate)-2.414f*l->pitch_i,limit);
    l->trim+=symmetric(.025f*(trim-l->trim),.00044f);
    l->roll_i=symmetric(l->roll_i+.0048f*a->roll,w*.062f);
    /* 快速升降时避免将连杆振动作为横滚指令再放大。保留静态偏载补偿。 */
    float correction=(.45f-.29f*moving)*a->roll+(.012f-.010f*moving)*a->roll_rate;
    const float half_track=.184f/2;  /* 双胎外宽 210 mm，单胎宽 26 mm */
    float diff=half_track*(w*correction+l->roll_i);
    l->diff+=symmetric((.05f-.028f*moving)*(symmetric(diff,.0055f*w)-l->diff),.00004f);
}

/* 理想轮速反馈包含后小腿随动分量。用两腿实测公共摆角及低通摆速补偿。 */
static void level_feedback(Level *l,const LegState legs[2],PositionLoop *position)
{
    float angle=.5f*((legs[0].angle-legs[0].angle0)+(legs[1].angle-legs[1].angle0));
    float delta=.1f*(angle-l->angle);
    l->angle+=delta;
    l->speed+=.05f*(500*delta-l->speed);
    position->swing=.98f*l->weight*l->angle;
    position->swing_rate=.65f*l->weight*l->speed;
    position->level_filter_ms=2*l->weight*fminf(1,fmaxf(0,(.039f-position->extension)/.014f));
}
