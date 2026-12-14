#pragma once
#include "control.h"
#include "joint_phase.h"
#include "vmc.h"

enum { LEG_SETTLE=150 };

/* 将虚拟弹簧和阻尼映射为电压，未标定 Kt，不推算实测力。 */
typedef struct {float kp,kd,swing,damping,support,ki;} LegGains;
typedef struct {
    LegGains tuning;
    float length0,angle0,length,angle,dl,da,integral,trim,velocity_mix;
} LegState;

static inline bool leg_measure(LegState *s,int side,const JointCalibration *p,const Sample *r,
                               int tick,float *u,float *d)
{
    int j=2*side,k=3*side,dir=side ? 1 : -1;
    int f=offset(r->angle[k],p->travel[j]), b=offset(r->angle[k+1],p->travel[j+1]);
    const float rad=6.28318531f/4096;
    /* 侧视低姿态局部几何，名义下伸 61 mm。参考计数来自此前低姿态相位试验。 */
    if(!vmc_position(-.154685f+dir*f*rad,3.296278f+dir*b*rad,u,d))return false;
    float len=hypotf(*u,*d),a=atan2f(*u,*d);
    if(tick<60){
        s->length0+=(len-s->length0)/(tick+1);
        s->length=len;
        s->angle0+=(a-s->angle0)/(tick+1);
        s->angle=a;
    }
    s->dl+=.35f*(500*(len-s->length)-s->dl);
    s->da+=.35f*(500*(a-s->angle)-s->da);
    s->length=len;
    s->angle=a;
    return true;
}

static inline bool leg_voltage(int side,const JointCalibration *p,const Sample *r,float u,float d,
                               float swing,float push,int unit_mv,float envelope,int volts[2],JointFrame *out)
{
    int j=2*side,k=3*side,dir=side ? 1 : -1;
    int f=offset(r->angle[k],p->travel[j]), b=offset(r->angle[k+1],p->travel[j+1]);
    float tau[2];
    if(!vmc_torque(u,d,swing,push,tau))return false;
    for(int m=0;m<2;m++){
        int q=lroundf(-dir*tau[m]/(.000030f*unit_mv));
        int mag=lroundf(envelope*fminf(abs(q),p->amplitude[j+m]));
        out->phase[m]=p->phase[j+m]-224*(m?b:f)+(q<0?-16384:16384);
        if(j+m==3)out->phase[m]+=s5_correction(r->angle[4]);
        out->amplitude[m]=mag;
        volts[m]=(q<0?-unit_mv:unit_mv)*mag;
    }
    return true;
}

static inline bool leg_output(LegState *s,int side,const JointCalibration *p,const Sample *r,
                       int tick,float step,float velocity,float envelope,int volts[2],JointFrame *out)
{
    float u,d;
    if(!leg_measure(s,side,p,r,tick,&u,&d))return false;
    int j=2*side;
    float len=s->length,a=s->angle;
    /* 由实际构型计算径向、切向等效力臂。随构型调节刚度和阻尼。 */
    float radial[2],tangent[2];
    if(!vmc_torque(u,d,0,1,radial)||!vmc_torque(u,d,len,0,tangent))return false;
    float gain=.00082f/(radial[0]*radial[0]+radial[1]*radial[1]);
    float lateral=.00064f/(tangent[0]*tangent[0]+tangent[1]*tangent[1]);
    float e=s->length0+step-len;
    float support=fminf(1,step/.0015f);
    LegGains g=s->tuning;
    if(!g.kp)g=(LegGains){1,1,1,1,1,1};
    /* 径向、切向单位力对应的关节力矩是速度雅可比的两行。
     * 升降时融合轮腿板 PLL 速度，减少编码器差分低通引入的相位滞后。 */
    float dir=side?.01f:-.01f;
    float dl=dir*(radial[0]*r->speed[j]+radial[1]*r->speed[j+1]);
    float da=dir*(tangent[0]*r->speed[j]+tangent[1]*r->speed[j+1])/len;
    dl=s->dl+s->velocity_mix*(dl-s->dl);
    da=s->da+s->velocity_mix*(da-s->da);
    float push=2.95f*g.support*support+gain*(1600*g.kp*e+14*g.kd*(velocity-dl))+s->integral;
    float swing=len*len*lateral*(1300*g.swing*(s->angle0+s->trim-a)-12*g.damping*da);
    /* 临近饱和时保留摆角反馈，优先降低共同轴向推力。 */
    float ceiling=INFINITY;
    for(int m=0;m<2;m++){
        float limit=.0009f*p->amplitude[j+m];
        float bias=tangent[m]*swing/len;
        ceiling=fminf(ceiling,(limit-copysignf(1,radial[m])*bias)/fabsf(radial[m]));
    }
    if(tick>=LEG_SETTLE && fabsf(e)<.002f && (push<ceiling || e<0))
        s->integral=fmaxf(-1.2f,fminf(1.2f,s->integral+5*g.ki*gain*e));
    push=fminf(push,fmaxf(0,ceiling));
    return leg_voltage(side,p,r,u,d,swing,push,30,envelope,volts,out);
}

static inline float smooth(float x)
{
    x=fmaxf(0,fminf(1,x));
    return x*x*(3-2*x);
}
