/* 支架辅助起立试验，ESP32 RAM 程序。默认禁驱动车轮。 */
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_rom_serial_output.h"
#include "esp_timer.h"
#include "can.h"
#include "position_lqi.h"
#ifdef STAND_SETTLE
#include "settle.h"
#endif

enum { RAMP=200, SETTLE=150, MOVE=300, HOLD=300, N=2*(RAMP+SETTLE+MOVE)+HOLD };
#include "robot_axes.h"

/* 仅用于 RAM 试验的串口计划帧。 */
typedef struct {
    uint16_t phase[4]; // 固定磁场台架专用，保持串口计划布局
    JointCalibration joints;
    uint16_t move, hold; /* 位置模式时间单位为拍，零 move 加非零限速表示原位锁腿 */
    uint16_t speed_limit; /* 0.01 rad/s，零表示不开轮 */
    int16_t pitch; /* 0.01° */
    uint32_t crc;
} Plan;
_Static_assert(sizeof(Plan)==32, "stand_plan.py frame size");

/* 仅用于固定磁场锁腿和标定。 */
static bool exchange_fixed(unsigned seq,const JointFrame cmd[2],Sample *r)
{
    ControlFrame frames[2]={0};
    for(int j=0;j<2;j++){
        frames[j].sequence=seq;
        frames[j].flags=FIXED_BALANCE;
        frames[j].wheel=r->ref+(j?r->differential:-r->differential);
        for(int k=0;k<2;k++)
            frames[j].joint[k]=((cmd[j].phase[k]+128)&0xff00)|cmd[j].amplitude[k];
    }
    return exchange_frames(seq,frames,frames+1,r,FIXED_BALANCE);
}

#ifdef STAND_MANUAL_REAR
/* STM32 的 TIM2 和速度环计数只在复位时清零。只在禁驱动阶段查询。 */
static void board_counters(void)
{
    for(int i=0;i<SLOT_COUNT;i++){
        unsigned id=uid_address(motor_uid[i]);
        Frame f;
        uint16_t key=0;
        unsigned ticks,pi=0;
        if(!can_request(id,WHEEL_QUERY,&key,2,WHEEL_DATA,&f))continue;
        memcpy(&ticks,f.data,4);
        if(wheel_slot(i+1)){
            key=8;
            if(!can_request(id,WHEEL_QUERY,&key,2,WHEEL_DATA,&f))continue;
            memcpy(&pi,f.data+4,4);
        }
        printf("BOARD %d %u %u\n",i+1,ticks,pi);
#ifdef STAND_RECOVER
        unsigned stats[2];
        const uint16_t keys[]={1,2,4,9};
        for(int j=0;j<4;j++){
            key=keys[j];
            if(!can_request(id,WHEEL_QUERY,&key,2,WHEEL_DATA,&f))continue;
            memcpy(stats,f.data,sizeof stats);
            if(key==4)printf("ENCODER %d %u %u\n",i+1,stats[0],stats[1]);
            else printf("TIM2 %d %u %u %u\n",i+1,key,stats[0],stats[1]);
        }
#endif
    }
}

static bool wheels_off(const char *label,const Sample *joints)
{
    JointFrame zero[2]={{.sequence=1,.flags=WHEEL_SPEED},{.sequence=1,.flags=WHEEL_SPEED}};
    Sample wheels={0};
    bool ok=exchange(1,zero,&wheels);
    printf("%s %u %u %u %u\n",label,joints->enabled,joints->valid,wheels.enabled,wheels.valid);
    return ok && wheels.enabled==0 && wheels.valid==48;
}
#endif

static void angles(const Sample *r)
{
    for(int j=0;j<6;j++)printf(" %u",r->angle[j]);
    putchar('\n');
}

static bool receive_plan(Plan *p)
{
    unsigned n=0;
    for(int k=0;k<18000;k++){
        if(k%10==0){
            Attitude a;
            balance_read(&a);
            printf("IMU %u %d %d %d\n",a.samples,(int)(a.pitch*5729.58f),(int)(a.rate*5729.58f),(int)(a.bias[1]*5729.58f));
        }
        while(n<sizeof *p && esp_rom_output_rx_one_char((uint8_t *)p+n)==0)n++;
        if(n==sizeof *p)return can_crc32(p,sizeof *p-4)==p->crc;
        vTaskDelay(10);
    }
    return false;
}

/* 400 ms 建立励磁，300 ms 稳定，600 ms 伸展，600 ms 保持，原路回落并释放。 */
static unsigned command(const Plan *p,int i,JointFrame cmd[2])
{
    int t=i<N/2 ? i : N-1-i;
    int f=t-RAMP-SETTLE;
    if(f<0)f=0;
    if(f>MOVE)f=MOVE;
    int ramp=t<RAMP?t:RAMP;
    unsigned mask=0;
    for(int j=0;j<4;j++){
        JointFrame *c=&cmd[j/2];
        c->sequence=i;
        c->phase[j%2]=p->phase[j]+p->joints.travel[j]*f/MOVE;
        c->amplitude[j%2]=p->joints.amplitude[j]*ramp/RAMP;
        if(c->amplitude[j%2])mask|=1u<<j;
    }
    return mask;
}

/* 下垂转收腿，四板均已验证正电角对应编码器负方向。以磁场角给静态刚度，
   位置误差补偿重力和摩擦。负载失步时不再继续推磁场。 */
static bool fold(const Plan *p,int i,const Sample *origin,const Sample *r,
                 int *trim,JointFrame cmd[2])
{
    int n=2*(RAMP+SETTLE+p->move)+p->hold;
    int t=(!p->move || i<n/2) ? i : n-1-i;
    int f=t-RAMP-SETTLE;
    if(f<0)f=0;
    if(f>p->move)f=p->move;
    for(int j=0;j<4;j++){
        int k=j+j/2;
        int span=offset(p->joints.travel[j],origin->angle[k]);
        int step=p->move ? span*f/p->move : 0;
        int actual=offset(r->angle[k],origin->angle[k]);
        int error=step-actual;
        if(abs(error)>65 || abs(span)>500)return false;
        /* 14 极对。带载落后时按实测转角限住磁场超前量，避免越过力矩峰。 */
        int advance=304*error+trim[j]+2*error;
        if(advance>14000)advance=14000;
        else if(advance< -14000)advance=-14000;
        else trim[j]+=2*error;
        JointFrame *c=&cmd[j/2];
        c->phase[j%2]=p->phase[j]-224*actual-advance;
        c->sequence=i;
        c->amplitude[j%2]=p->joints.amplitude[j]*(t<RAMP?t:RAMP)/RAMP;
    }
    return true;
}

#if defined(STAND_VMC) || defined(STAND_VMC_LQI)
#include "vmc_probe.h"
#endif

#ifdef STAND_RECOVER
#include "recover.h"
#endif

void app_main(void)
{
    can_init();
    balance_start();
    vTaskDelay(400);
    can_send(STOP_ALL,NULL,0);
    vTaskDelay(25);
    if(!identify()){puts("IDENTITY");return;}
    JointFrame cmd[2]={{.flags=JOINT_FIELD},{.flags=JOINT_FIELD}};
    Sample idle={0},start={0};
    for(int k=0;k<60;k++){
        cmd[0].sequence=cmd[1].sequence=k;
        if(!exchange(k,cmd,&idle)||idle.enabled||idle.valid!=15){puts("PREFLIGHT");return;}
        if(!k)start=idle;
        for(int j=0;j<6;j++)if(!wheel_slot(j+1)&&abs(offset(idle.angle[j],start.angle[j]))>20){
            puts("NOT STILL");return;
        }
        vTaskDelay(4);
    }
#ifdef STAND_SETTLE
    puts("STAND_SETTLE");
#elif defined(STAND_ONCE)
    puts("STAND_ONCE");
#elif defined(STAND_VMC)
    puts("STAND_VMC");
#elif defined(STAND_VMC_LQI)
    puts("STAND_VMC_LQI");
#ifdef STAND_RECOVER
    puts("RECOVER");
#endif
#elif defined(STAND_MANUAL_REAR)
    puts("STAND_MANUAL_REAR");
#endif
#ifdef STAND_MANUAL_REAR
    wheels_off("IDLE",&idle);
    board_counters();
#endif
    printf("READY");angles(&idle);
    Plan p;
    if(!receive_plan(&p))return;
#ifdef STAND_RECOVER
    recover_pose(&p,idle);
    puts("FINISH");
    return;
#endif
#ifdef STAND_VMC
    vmc_probe(&p,idle);
    return;
#endif
    int total=p.move ? 2*(RAMP+SETTLE+p.move)+p.hold : N;
#ifdef STAND_VMC_LQI
    if(p.speed_limit!=4000 || p.move<2 || p.move>75 || p.hold!=1800 || p.pitch)return;
    LegState legs[2]={0};
    bool use_lqi=true;
    enum { LEG_START=4000, PLATEAU=500 };
    const int ramp=250+30*p.move;
    const int duration=2*(SETTLE+ramp+250)+PLATEAU;
    const int test_end=LEG_START+duration+2000;
    printf("STROKE %d %d %d %d\n",p.move,LEG_START,ramp,duration);
#else
    bool use_lqi=p.speed_limit && !(p.joints.amplitude[0]|p.joints.amplitude[1]|p.joints.amplitude[2]|p.joints.amplitude[3]);
#endif
    bool locked=p.speed_limit && !p.move;
    bool continuous=use_lqi || locked;
#ifdef STAND_SETTLE
    if(!use_lqi || locked)return;
#endif
#ifdef STAND_ONCE
    if(!locked)return;
    int stable=0,brake=-1;
#endif
    if(p.speed_limit && (!param_valid(P_VMAX,p.speed_limit) ||
       (!continuous && p.speed_limit>200) || p.hold<=150))return;
    if(locked){
        cmd[0].sequence=cmd[1].sequence=0;
        if(!exchange(0,cmd,&idle) || idle.enabled || idle.valid!=15)return;
        /* 参考相位随 AS5600 计数反向变化，每计数 14 极对 × 16。 */
        for(int j=0;j<4;j++){
            int angle=idle.angle[j+j/2];
            if(!p.joints.amplitude[j] || abs(offset(angle,p.joints.travel[j]))>32)return;
            p.phase[j]-=224*offset(angle,p.joints.travel[j]);
            p.joints.travel[j]=angle;
        }
    }
    if(continuous)total=p.hold;
    Sample *log=calloc(total,sizeof(Sample));
    if(!log){puts("NO LOG");return;}
    int trim[4]={0};
    WheelHistory history={0};
    Balance feedback={0};
#ifdef STAND_VMC_LQI
    PositionLoop position=balance_loop;
#else
    PositionLoop position={.fixed_gain=true,.integral_pct=100};
#if defined(STAND_MANUAL_REAR) && !defined(STAND_SETTLE) && !defined(STAND_ONCE)
    position.filter_ms=IDLE_FILTER_MS;
#endif
#endif
    /* 双轮收到指令后只预填 10 拍插值历史，不等姿态触发。 */
    int first=use_lqi ? 10 : RAMP+SETTLE+p.move+150;
    const int signs[]={1,1}; /* 本机前推，两轮原始编码器均递增 */
    int centre[2]={0};
    int stopped=-1;
    bool rear=false;
    int pitch_max=5000;
#ifndef STAND_MANUAL_REAR
    bool rising=false;
    float lift=0;
    uint32_t stamp=0;
#endif
    float limit=p.speed_limit*.01f;
    unsigned last=esp_timer_get_time(),prev=0;
    int n=0,reason=0;
    TickType_t tick=xTaskGetTickCount();
    int end=continuous ? INT32_MAX : total;
    for(int i=0;i<end;i++){
        uint8_t c;
        while(esp_rom_output_rx_one_char(&c)==0){
            if(c!='K'){reason=1;goto stop;}
            last=esp_timer_get_time();
        }
        if((unsigned)esp_timer_get_time()-last>250000){reason=2;break;}
        unsigned mask=0;
        if(use_lqi){
            cmd[0].sequence=cmd[1].sequence=i;
        }else if(p.move || locked){
            if(!fold(&p,i,&idle,i?log+(i-1)%total:&idle,trim,cmd)){reason=6;break;}
            for(int j=0;j<4;j++)if(cmd[j/2].amplitude[j%2])mask|=1u<<j;
        }else mask=command(&p,i,cmd);
        Sample sample={0};
        Sample *r=&sample;
        Attitude a;
        balance_read(&a);
        r->pitch=lroundf(a.pitch*5729.578f);
        r->rate=lroundf(a.rate*5729.578f);
#ifdef STAND_VMC_LQI
        if(!reason && i==test_end){reason=14;break;}
        if(abs(r->pitch)>3000){
            if(!reason)reason=8;
            break;
        }
#endif
#ifdef STAND_SETTLE
        if(!reason && i==SETTLE_END){reason=14;break;}
        if(!reason && abs(r->pitch)>3000){reason=8;break;}
#endif
        /* 只在计划首拍判定支撑方向，行驶中不重新放宽。 */
        if(locked && i==0)
            rear=r->pitch>=-5700 && r->pitch<=-5000 && abs(p.pitch)<=500;
        if(rear && r->pitch>=p.pitch-400)rear=false;
#if defined(STAND_MANUAL_REAR) && !defined(STAND_ONCE)
        /* 持续平衡允许从前膝支撑（实测约 +57°）起步。 */
        if(continuous && i==0 && r->pitch>5000 && abs(p.pitch)<=500)
            pitch_max=6000;
        if(r->pitch<=5000)pitch_max=5000;
#endif
#ifndef STAND_MANUAL_REAR
        if(rear && i==first)stamp=a.stamp;
        if(rear && i>first && a.samples>IMU_ZERO){
            /* 只有回落到起始角才视为重新着地，角速度瞬时过零可能是振动。 */
            lift+=a.rate*((a.stamp-stamp)*1e-6f);
            stamp=a.stamp;
            if(a.rate>.1f)rising=true;
            const Sample *prev_sample=log+(i-1)%total;
            bool returned=rising && lift<=0 && a.rate<0;
            bool at_speed=prev_sample->wheel[0]+prev_sample->wheel[1]<=-2*p.speed_limit;
            if(prev_sample->ref==-(int)p.speed_limit && (returned || at_speed)){
                printf("REAR %d %d %d %d %d %d %d\n",i,r->pitch,r->rate,prev_sample->wheel[0],
                       prev_sample->wheel[1],at_speed,(int)lroundf(lift*5729.578f));
                reason=10;
                break;
            }
        }
#endif
        bool fallen=continuous ? (r->pitch < (rear ? -5700 : -5000) || r->pitch>pitch_max)
                               : (abs(r->pitch-p.pitch)>400 || fabsf(a.rate)>1.2f);
        if(p.speed_limit && (a.samples<=IMU_ZERO || fallen || fabsf(a.roll)>.20f)){
            if(!use_lqi){reason=8;break;}
            if(!reason)reason=8;
        }
        bool drive=p.speed_limit && !reason && i>=first &&
                   (continuous || i<first+p.hold-150);
        if(drive){
            const Sample *last_sample=log+(i-1)%total;
            for(int j=0;j<4;j++){
#ifdef STAND_VMC_LQI
                int extension=offset(last_sample->angle[j+j/2],p.joints.travel[j])*(j==1||j==2?1:-1);
                if(extension < -36 || extension > (i<LEG_START ? 36 : 870)){
#else
                if(abs(offset(last_sample->angle[j+j/2],p.joints.travel[j]))>16){
#endif
                    reason=7;
                    if(!use_lqi)goto stop;
                    drive=false;
                }
            }
            /* 只有收腿往返试验使用支架的行程和低速条件。 */
            if(!continuous){
                for(int j=0;j<2;j++){
                    unsigned wheel=last_sample->angle[2+3*j];
                    if(i==first)centre[j]=wheel;
                    if(abs(offset(wheel,centre[j]))>140 || abs(last_sample->wheel[j])>300){
                        reason=9;
                        goto stop;
                    }
                }
            }
        }
        if(drive){
            r->ref=lroundf(100*fminf(limit,fmaxf(-limit,feedback.reference)));
            if(use_lqi){
                /* 左右轮累计转角差反馈，共同的平衡输出优先。 */
                int gap=p.speed_limit-abs(r->ref);
                float delta=(history.wheel_sum[0]-history.wheel_sum[1])*(100*3.14159265f/4096);
                r->differential=lroundf(fminf(gap,fmaxf(-gap,3*delta)));
            }
#ifdef STAND_ONCE
            if(brake>=0)r->ref=0;
#endif
            mask|=48;
        }
#ifdef STAND_VMC_LQI
        ControlFrame uq[2]={0};
        int k=i-LEG_START;
        float step=0;
        int mv[4]={0};
        if(drive && k>=0 && k<duration){
            int t=k<duration/2?k:duration-1-k;
            float envelope=smooth((t-60)*.01f);
            float x=fmaxf(0,fminf(1,(t-SETTLE)/(float)ramp));
            step=.001f*p.move*smooth(x);
            float velocity=(t==k?1:-1)*.5f*p.move*6*x*(1-x)/ramp;
            for(int j=0;j<2;j++){
                if(!leg_output(&legs[j],j,&p.joints,log+(i-1)%total,k,step,velocity,envelope,mv+2*j,uq+j)){
                    reason=6;goto stop;
                }
            }
            position.extension=.5f*(legs[0].length-legs[0].length0+legs[1].length-legs[1].length0);
            for(int j=0;j<4;j++)if(mv[j])mask|=1u<<j;
        }
#endif
        if(use_lqi && reason && stopped<0){
            stopped=i;
            end=i+200;
        }
        bool sent;
#ifdef STAND_VMC_LQI
        if(use_lqi)sent=exchange_uq(i,uq,r,drive);
        else
#endif
            sent=drive ? exchange_fixed(i,cmd,r) : exchange(i,cmd,r);
        if(!sent){reason=3;break;}
        log[i%total]=sample;
        n++;
        /* 四个 TIM2 不同步，每路反馈可能仍是前一拍。 */
        if(r->valid!=(drive?63:15)||((r->enabled^mask)&(r->enabled^prev))){reason=4;break;}
        for(int j=0;j<4;j++){
            int k=j+j/2;
            if((!p.move && abs(offset(r->angle[k],idle.angle[k]))>32)||abs(r->speed[j])>250){
                if(!use_lqi){reason=5;goto stop;}
                if(!reason)reason=5;
            }
        }
        if(p.speed_limit && !reason && i>=first-10 && (continuous || i<first+p.hold-150)){
            int angle[6]={[2]=r->angle[2],[5]=r->angle[5]};
            int speed[6]={[2]=r->wheel[0],[5]=r->wheel[1]};
            unsigned count=feedback.evaluations;
            if(use_lqi){
#ifdef STAND_SETTLE
                Motion m=motion(i);
#else
                Motion m={0};
#endif
                if(balance_align(&feedback,&history,r->us,&a,angle,speed,signs))
                    feedback.reference=position_lqi(&position,&feedback,&a,r->ref*.01f,m);
#ifdef STAND_SETTLE
                if(i%10==0)
                    printf("X %d %d %d %d %d %d %d %d %d\n",i,history.wheel_sum[0],history.wheel_sum[1],
                           r->pitch,r->rate,r->wheel[0],r->wheel[1],r->ref,(int)lroundf(100*m.mm));
#endif
            }else{
                a.pitch-=p.pitch/5729.578f;
                balance_step(&feedback,&history,r->us,&a,angle,speed,signs,r->ref*.01f);
            }
            if(i>=first-1 && feedback.evaluations==count){
                reason=8;
                if(!use_lqi)break;
            }
#ifdef STAND_ONCE
            /* 单次场地试验。判定和收尾都在 ESP 上，不依赖主机收包时间。 */
            if(drive){
                if(brake>=0){
                    if((r->wheel[0]>=-50 && r->wheel[1]>=-50) || i-brake>=100){
                        reason=12;
                        break;
                    }
                }else{
                    bool upright=abs(r->pitch-p.pitch)<=400 && abs(r->rate)<=1500 && r->enabled==63;
                    stable=upright ? stable+1 : 0;
                    if(stable>=250){reason=11;break;}
                    /* 半圈轮角约 102 mm。场地后方有线，余量用于减速。 */
                    if(abs(history.wheel_sum[0])>=2048 || abs(history.wheel_sum[1])>=2048){
                        if(!rear || r->wheel[0]>=0 || r->wheel[1]>=0){reason=12;break;}
                        brake=i;
                    }else if(i-first+1>=1000){reason=13;break;}
                }
            }
#endif
        }
#ifdef STAND_VMC_LQI
        if(drive && k>=0 && k<duration && i%10==0)
            printf("V %d %d %d %d %d %d %d %d %d\n",i,(int)lroundf(step*1e6f),
                   (int)lroundf((legs[0].length-legs[0].length0)*1e6f),
                   (int)lroundf((legs[1].length-legs[1].length0)*1e6f),
                   mv[0],mv[1],mv[2],mv[3],r->pitch);
#endif
        if(continuous && i%25==0)
            printf("T %d %d %d %d %d %d %d\n",i,r->pitch,r->rate,r->wheel[0],r->wheel[1],r->ref,reason);
        if(continuous && (i%100==0 || i==first+1
#ifdef STAND_VMC_LQI
           || (k>=0 && k<duration && i%10==0)
#endif
           ))
            printf("J %d %u %u %u %u %u %u\n",i,r->enabled,r->valid,r->angle[0],r->angle[1],r->angle[3],r->angle[4]);
        prev=mask;
        vTaskDelayUntil(&tick,2);
    }
stop:
    command(&p,0,cmd);
#ifdef STAND_MANUAL_REAR
    /* 锁腿时只由操作员广播停机。原有故障路径用零输出帧释放，下一次交换回读。 */
    if(locked && reason!=1){
        can_send(CONTROL_A,cmd,8);
        can_send(CONTROL_B,cmd+1,8);
    }else
#endif
    {
        can_send(STOP_ALL,NULL,0);
    }
    vTaskDelay(30);
    can_flush();
    bool ok=exchange(0,cmd,&idle)&&idle.enabled==0&&idle.valid==15;
#ifdef STAND_MANUAL_REAR
    if(continuous)ok=wheels_off("OFF",&idle) && ok;
#endif
#ifdef STAND_ONCE
    printf("TRIAL %d %d %d %d\n",stable,brake,history.wheel_sum[0],history.wheel_sum[1]);
#endif
    if(continuous && stopped<0 && n>first)stopped=n;
    if(continuous)printf("WINDOW %d %d\n",n>first && (stopped<0 || stopped>first) ? first : -1,stopped);
    printf("STOP %d %d %d",n,ok,reason);angles(&idle);
    int begin=n>total ? n-total : 0;
    for(int i=begin;i<n;i++){
        Sample *r=log+i%total;
        printf("D %u %u %u",r->us-log[begin%total].us,r->enabled,r->valid);
        for(int j=0;j<4;j++)printf(" %d",r->speed[j]);
        angles(r);
        if(continuous && (r->valid&48))printf("U %d %d %d\n",i,r->duty[0],r->duty[1]);
        if(continuous || (i>=first-10 && i<first+p.hold-150))
            printf("B %d %d %d %d %d %d\n",i,r->pitch,r->rate,r->wheel[0],r->wheel[1],r->ref);
        if(i%100==0)vTaskDelay(1);
    }
    puts("FINISH");
}
