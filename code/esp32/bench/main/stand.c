/* 支架辅助起立试验，ESP32 RAM 程序。默认禁驱动车轮。 */
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_rom_serial_output.h"
#include "esp_timer.h"
#include "can.h"

enum { RAMP=200, SETTLE=150, MOVE=300, HOLD=300, N=2*(RAMP+SETTLE+MOVE)+HOLD };
static const UID expected[SLOT_COUNT]={
    {{0x05d7ff35,0x37375742,0x43245267}}, {{0x05d8ff33,0x39344147,0x43025180}},
    {{0x05d9ff39,0x39375746,0x43065522}}, {{0x05d9ff32,0x37314e4b,0x43083064}},
    {{0x05d6ff36,0x3833424e,0x43104866}}, {{0x05d9ff33,0x38305450,0x43235770}}
};
typedef struct {
    uint16_t phase[4];
    int16_t travel[4];  /* 电角位移、位置目标或锁腿相位对应的编码器计数 */
    uint8_t amplitude[4];
    uint16_t move, hold; /* 位置模式时间单位为拍，零 move 加非零限速表示原位锁腿 */
    uint16_t speed_limit; /* 0.01 rad/s，零表示不开轮 */
    int16_t pitch; /* 0.01° */
    uint32_t crc;
} Plan;
_Static_assert(sizeof(Plan)==32, "stand_plan.py frame size");

typedef struct {
    unsigned us;
    uint16_t angle[6];
    int16_t speed[4];
    uint8_t enabled, valid;
    int16_t wheel[2], pitch, rate, ref, duty[2];
} Sample;

static bool identify(void)
{
    for(int i=0;i<SLOT_COUNT;i++){
        unsigned id=uid_address(expected[i]);
        UID uid;
        DeviceInfo d;
        if(!can_identity(id,&uid)||!uid_equal(uid,expected[i])||
           !can_describe(id,DISCOVER,0,&d)||!d.app||d.slot!=i+1||
           !(d.flags&PARAM_READY)||d.version!=1187)return false;
    }
    return true;
}

static bool exchange(unsigned sequence,const JointFrame cmd[2],Sample *r,bool drive)
{
    r->enabled=r->valid=0;
    r->us=esp_timer_get_time();
    if(drive){
        for(int j=0;j<2;j++){
            ControlFrame c={.sequence=sequence,.flags=FIXED_BALANCE,.wheel=r->ref};
            for(int k=0;k<2;k++)
                c.joint[k]=((cmd[j].phase[k]+128)&0xff00)|cmd[j].amplitude[k];
            if(!can_send(j ? CONTROL_B : CONTROL_A,&c,8))return false;
        }
    }else if(!can_send(CONTROL_A,cmd,8)||!can_send(CONTROL_B,cmd+1,8))return false;
    unsigned mask=0;
    while(mask!=63) {
        Frame f;
        if (!can_receive(&f,2000) || (unsigned)esp_timer_get_time()-r->us>=2000) return false;
        unsigned i=f.id-FEEDBACK_BASE;
        if (i>=6||f.len!=(!drive&&wheel_slot(i+1)?4:8)||(f.data[1]>>4)!=(sequence&15)) continue;
        WheelFeedback fb={0};
        memcpy(&fb,f.data,f.len);
        r->angle[i]=fb.encoder.angle_seq&4095;
        if(wheel_slot(i+1)){
            r->wheel[i/3]=fb.encoder.speed_centi_rad_s;
            r->duty[i/3]=wheel_duty(fb.drive);
            if(drive){
                if(wheel_status(fb.drive)&1)r->valid|=16u<<(i/3);
                if(wheel_status(fb.drive)&128)r->enabled|=16u<<(i/3);
            }
        }else{
            unsigned j=i-i/3;
            r->speed[j]=fb.encoder.speed_centi_rad_s;
            if (wheel_status(fb.drive)&1) r->valid|=1u<<j;
            if (wheel_status(fb.drive)&128) r->enabled|=1u<<j;
        }
        mask|=1u<<i;
    }
    return true;
}

static int offset(unsigned a,unsigned origin)
{
    return (int)((a-origin+2048)&4095)-2048;
}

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
        c->phase[j%2]=p->phase[j]+p->travel[j]*f/MOVE;
        c->amplitude[j%2]=p->amplitude[j]*ramp/RAMP;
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
        int span=offset(p->travel[j],origin->angle[k]);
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
        c->amplitude[j%2]=p->amplitude[j]*(t<RAMP?t:RAMP)/RAMP;
    }
    return true;
}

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
        if(!exchange(k,cmd,&idle,false)||idle.enabled||idle.valid!=15){puts("PREFLIGHT");return;}
        if(!k)start=idle;
        for(int j=0;j<6;j++)if(!wheel_slot(j+1)&&abs(offset(idle.angle[j],start.angle[j]))>20){
            puts("NOT STILL");return;
        }
        vTaskDelay(4);
    }
    printf("READY");angles(&idle);
    Plan p;
    if(!receive_plan(&p))return;
    int total=p.move ? 2*(RAMP+SETTLE+p.move)+p.hold : N;
    bool wheels_only=p.speed_limit && !(p.amplitude[0]|p.amplitude[1]|p.amplitude[2]|p.amplitude[3]);
    bool locked=p.speed_limit && !p.move;
    bool continuous=wheels_only || locked;
    if(p.speed_limit && (!param_valid(P_VMAX,p.speed_limit) ||
       (!continuous && p.speed_limit>200) || p.hold<=150))return;
    if(locked){
        cmd[0].sequence=cmd[1].sequence=0;
        if(!exchange(0,cmd,&idle,false) || idle.enabled || idle.valid!=15)return;
        /* 参考相位随 AS5600 计数反向变化，每计数 14 极对 × 16。 */
        for(int j=0;j<4;j++){
            int angle=idle.angle[j+j/2];
            if(!p.amplitude[j] || abs(offset(angle,p.travel[j]))>32)return;
            p.phase[j]-=224*offset(angle,p.travel[j]);
            p.travel[j]=angle;
        }
    }
    if(continuous)total=p.hold;
    Sample *log=calloc(total,sizeof(Sample));
    if(!log){puts("NO LOG");return;}
    int trim[4]={0};
    WheelHistory history={0};
    Balance feedback={0};
    /* 双轮收到指令后只预填 10 拍插值历史，不等姿态触发。 */
    int first=wheels_only ? 10 : RAMP+SETTLE+p.move+150;
    const int signs[]={1,1}; /* 本机前推，两轮原始编码器均递增 */
    int centre[2]={0};
    int stopped=-1;
    bool rear=false, rising=false;
    float lift=0;
    uint32_t stamp=0;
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
        if(wheels_only){
            cmd[0].sequence=cmd[1].sequence=i;
        }else if(p.move || locked){
            if(!fold(&p,i,&idle,i?log+(i-1)%total:&idle,trim,cmd)){reason=6;break;}
            for(int j=0;j<4;j++)if(cmd[j/2].amplitude[j%2])mask|=1u<<j;
        }else mask=command(&p,i,cmd);
        Sample *r=log+i%total;
        r->ref=0;
        Attitude a;
        balance_read(&a);
        r->pitch=lroundf(a.pitch*5729.578f);
        r->rate=lroundf(a.rate*5729.578f);
        /* 仅允许从已测后膝支撑位置起身一次。回正后再倾倒不重启。 */
        if(locked && i==0)
            rear=r->pitch>=-5700 && r->pitch<=-5000 && abs(p.pitch)<=500;
        if(rear && r->pitch>=p.pitch-400)rear=false;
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
        bool fallen=continuous ? (r->pitch < (rear ? -5700 : -5000) || r->pitch>5000)
                               : (abs(r->pitch-p.pitch)>400 || fabsf(a.rate)>1.2f);
        if(p.speed_limit && (a.samples<=IMU_ZERO || fallen || fabsf(a.roll)>.20f)){
            if(!wheels_only){reason=8;break;}
            if(!reason)reason=8;
        }
        bool drive=p.speed_limit && !reason && i>=first &&
                   (continuous || i<first+p.hold-150);
        if(drive){
            const Sample *last_sample=log+(i-1)%total;
            for(int j=0;j<4;j++){
                if(abs(offset(last_sample->angle[j+j/2],p.travel[j]))>16){
                    reason=7;
                    if(!wheels_only)goto stop;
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
            mask|=48;
        }
        if(wheels_only && reason && stopped<0){
            stopped=i;
            end=i+200;
        }
        if(!exchange(i,cmd,r,drive)){reason=3;break;}
        n++;
        /* 四个 TIM2 不同步，每路反馈可能仍是前一拍。 */
        if(r->valid!=(drive?63:15)||((r->enabled^mask)&(r->enabled^prev))){reason=4;break;}
        for(int j=0;j<4;j++){
            int k=j+j/2;
            if((!p.move && abs(offset(r->angle[k],idle.angle[k]))>32)||abs(r->speed[j])>250){
                if(!wheels_only){reason=5;goto stop;}
                if(!reason)reason=5;
            }
        }
        if(p.speed_limit && !reason && i>=first-10 && (continuous || i<first+p.hold-150)){
            int angle[6]={[2]=r->angle[2],[5]=r->angle[5]};
            int speed[6]={[2]=r->wheel[0],[5]=r->wheel[1]};
            a.pitch-=p.pitch/5729.578f;
            unsigned count=feedback.evaluations;
            balance_step(&feedback,&history,r->us,&a,angle,speed,signs,r->ref*.01f);
            if(i>=first-1 && feedback.evaluations==count){
                reason=8;
                if(!wheels_only)break;
            }
        }
        if(continuous && i%25==0)
            printf("T %d %d %d %d %d %d %d\n",i,r->pitch,r->rate,r->wheel[0],r->wheel[1],r->ref,reason);
        if(locked && i%100==0)
            printf("J %d %u %u %u %u %u %u\n",i,r->enabled,r->valid,r->angle[0],r->angle[1],r->angle[3],r->angle[4]);
        prev=mask;
        vTaskDelayUntil(&tick,2);
    }
stop:
    can_send(STOP_ALL,NULL,0);
    vTaskDelay(30);
    can_flush();
    command(&p,0,cmd);
    bool ok=exchange(0,cmd,&idle,false)&&idle.enabled==0&&idle.valid==15;
    if(locked && n>first)stopped=n;
    if(continuous)printf("WINDOW %d %d\n",n>first && (stopped<0 || stopped>first) ? first : -1,stopped);
    printf("STOP %d %d %d",n,ok,reason);angles(&idle);
    int begin=n>total ? n-total : 0;
    for(int i=begin;i<n;i++){
        Sample *r=log+i%total;
        printf("D %u %u %u",r->us-log[begin%total].us,r->enabled,r->valid);
        for(int j=0;j<4;j++)printf(" %d",r->speed[j]);
        angles(r);
        if(locked && (r->valid&48))printf("U %d %d %d\n",i,r->duty[0],r->duty[1]);
        if(continuous || (i>=first-10 && i<first+p.hold-150))
            printf("B %d %d %d %d %d %d\n",i,r->pitch,r->rate,r->wheel[0],r->wheel[1],r->ref);
        if(i%100==0)vTaskDelay(1);
    }
    puts("FINISH");
}
