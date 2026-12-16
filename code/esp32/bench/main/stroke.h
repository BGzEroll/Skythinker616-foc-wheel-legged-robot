#pragma once
/* 一次伸出、保持、回收。每次往返都在同一个双轮平衡会话内执行。
 * 位移 mm，时间 2 ms，电压步长 30 mV。kp、kd 和摆角增益用百分数。 */
typedef struct {
    uint16_t ramp,hold;
    uint8_t mm,amplitude,kp,kd,swing,damping,support,ki;
    uint32_t crc;
} StrokePlan;
_Static_assert(sizeof(StrokePlan)==16,"stroke frame");

typedef struct {
    StrokePlan plan,rx;
    unsigned received;
    int start,duration;
    LegState legs[2];
} Stroke;

static bool stroke_rx(Stroke *s,uint8_t c,int i,int transfer)
{
    if(!s->received){
        if(c!='V')return false;
        s->received=1;
        return true;
    }
    ((uint8_t *)&s->rx)[s->received-1]=c;
    if(s->received++<sizeof(StrokePlan))return true;
    s->received=0;
    StrokePlan x=s->rx;
    if(x.crc!=can_crc32(&x,sizeof x-4) || x.mm<2 || x.mm>75 || x.ramp<250 ||
       x.amplitude>223 || i<transfer+2000 || s->duration){
        puts("DECLINED");
        return true;
    }
    s->plan=x;
    s->legs[0]=s->legs[1]=(LegState){0};
    s->start=i;
    s->duration=2*(SETTLE+x.ramp+250)+x.hold;
    printf("STROKE %d %d %d %d\n",x.mm,i,x.ramp,s->duration);
    printf("GAINS %d %d %d %d %d %d %d %d\n",x.hold,x.amplitude,x.kp,x.kd,x.swing,x.damping,x.support,x.ki);
    return true;
}

static bool stroke_step(Stroke *s,int i,const JointCalibration *p,const Sample *prev,ControlFrame cmd[2],
                        PositionLoop *position,const Sample *r)
{
    int k=i-s->start;
    if(k==s->duration){
        s->duration=0;
        position->extension=0;
        printf("RETURNED %d\n",i);
        return true;
    }
    const StrokePlan *x=&s->plan;
    int t=k<s->duration/2?k:s->duration-1-k;
    float a=fminf(1,fmaxf(0,(t-SETTLE)/(float)x->ramp));
    /* 五次插值使起停时速度、加速度连续，回程速度反号。 */
    float step=.001f*x->mm*a*a*a*(10+a*(6*a-15));
    float velocity=(t==k?1:-1)*.5f*x->mm*30*a*a*(1-a)*(1-a)/x->ramp;
    float envelope=smooth((t-60)*.01f);
    JointCalibration motion=*p;
    memset(motion.amplitude,x->amplitude,4);
    int mv[4];
    for(int j=0;j<2;j++){
        LegState *leg=s->legs+j;
        /* 低位保持原摆角环。随实测伸长从 6 到 28 mm 平滑切到中高位参数。 */
        float blend=smooth((leg->length-leg->length0-.006f)/.022f);
        leg->tuning=(LegGains){.01f*x->kp,.01f*x->kd,
                              1+blend*(.01f*x->swing-1),1+blend*(.01f*x->damping-1),
                              .01f*x->support,.01f*x->ki};
        if(!leg_output(leg,j,&motion,prev,k,step,velocity,envelope,mv+2*j,cmd+j))return false;
    }
    float l=s->legs[0].length-s->legs[0].length0;
    float h=s->legs[1].length-s->legs[1].length0;
    position->extension=.5f*(l+h);
    if(k%10==0)
        printf("V %d %d %d %d %d %d %d %d %d\n",i,(int)lroundf(1e6f*step),
               (int)lroundf(l*1e6f),(int)lroundf(h*1e6f),mv[0],mv[1],mv[2],mv[3],r->pitch);
    return true;
}
