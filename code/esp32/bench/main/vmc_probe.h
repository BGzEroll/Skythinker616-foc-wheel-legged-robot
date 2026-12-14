#include "leg_control.h"

#ifdef STAND_VMC
static bool probe_output(LegState *s,int side,const JointCalibration *p,const Sample *r,
                         int tick,float step,float envelope,int volts[2],JointFrame *out)
{
    float u,d;
    if(!leg_measure(s,side,p,r,tick,&u,&d))return false;
    float len=s->length,a=s->angle;
    float push=fminf(5400*step, 3.24f+300*(step-.0006f))+1700*(s->length0+step-len)-14*s->dl;
    float swing=len*len*(1200*(s->angle0-a)-10*s->da);
    return leg_voltage(side,p,r,u,d,swing,push,15,envelope,volts,out);
}

static void vmc_probe(const Plan *p,Sample idle)
{
    if(p->speed_limit || p->move!=MOVE || p->hold!=HOLD)return;
    for(int j=0;j<4;j++)
        if(abs(offset(idle.angle[j+j/2],p->joints.travel[j]))>32 || !p->joints.amplitude[j])return;
    Sample *log=calloc(N,sizeof(Sample));
    if(!log)return;
    LegState legs[2]={0};
    JointFrame cmd[2]={{.flags=JOINT_FIELD},{.flags=JOINT_FIELD}};
    int n=0,reason=0;
    unsigned last=esp_timer_get_time(),prev=0;
    TickType_t tick=xTaskGetTickCount();
    for(int i=0;i<N;i++){
        uint8_t ch;
        while(!esp_rom_output_rx_one_char(&ch)){
            if(ch!='K'){reason=1;goto off;}
            last=esp_timer_get_time();
        }
        if((unsigned)esp_timer_get_time()-last>250000){reason=2;break;}
        int t=i<N/2 ? i : N-1-i;
        float envelope=smooth((t-60)*.01f);
        float step=.0015f*smooth((t-SETTLE)/(float)MOVE);
        Sample *r=log+i;
        int mv[4];
        unsigned mask=0;
        for(int j=0;j<2;j++){
            cmd[j].sequence=i;
            if(!probe_output(&legs[j],j,&p->joints,i?r-1:&idle,i,step,envelope,mv+2*j,cmd+j)){
                reason=6;goto off;
            }
        }
        for(int j=0;j<4;j++)if(mv[j])mask|=1u<<j;
        if(!exchange(i,cmd,r,false)){reason=3;break;}
        n++;
        if(r->valid!=15 || ((r->enabled^mask)&(r->enabled^prev))){reason=4;break;}
        prev=mask;
        for(int j=0;j<4;j++){
            int k=j+j/2;
            if(abs(offset(r->angle[k],idle.angle[k]))>32 || abs(r->speed[j])>250){
                reason=5;goto off;
            }
        }
        if(i%10==0){
            Attitude a;
            balance_read(&a);
            printf("V %d %d %d %d %d %d %d %d %d\n",i,(int)lroundf(step*1e6f),
                   (int)lroundf((legs[0].length-legs[0].length0)*1e6f),
                   (int)lroundf((legs[1].length-legs[1].length0)*1e6f),
                   mv[0],mv[1],mv[2],mv[3],(int)lroundf(a.pitch*5729.58f));
        }
        vTaskDelayUntil(&tick,2);
    }
off:
    can_send(STOP_ALL,NULL,0);
    vTaskDelay(30);
    can_flush();
    command(p,0,cmd);
    bool ok=exchange(0,cmd,&idle,false)&&!idle.enabled&&idle.valid==15;
    ok=wheels_off("OFF",&idle)&&ok;
    printf("STOP %d %d %d",n,ok,reason);angles(&idle);
    for(int i=0;i<n;i++){
        Sample *r=log+i;
        printf("D %u %u %u",r->us-log[0].us,r->enabled,r->valid);
        for(int j=0;j<4;j++)printf(" %d",r->speed[j]);
        angles(r);
        if(i%100==0)vTaskDelay(1);
    }
    free(log);
    puts("FINISH");
}
#endif
