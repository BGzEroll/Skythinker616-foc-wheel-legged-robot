/* 支架辅助起立试验，ESP32 RAM 程序。车轮不驱动，四关节接受静止或缓移的磁场。 */
#include <stdio.h>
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
    int16_t travel[4];  /* 有符号电角位移，每圈 65536 */
    uint8_t amplitude[4];
    uint32_t crc;
} Plan;

typedef struct {
    unsigned us;
    uint16_t angle[6];
    int16_t speed[4];
    uint8_t enabled, valid;
} Sample;

static bool identify(void)
{
    for(int i=0;i<SLOT_COUNT;i++){
        unsigned id=uid_address(expected[i]);
        UID uid;
        DeviceInfo d;
        if(!can_identity(id,&uid)||!uid_equal(uid,expected[i])||
           !can_describe(id,DISCOVER,0,&d)||!d.app||d.slot!=i+1||
           !(d.flags&PARAM_READY)||(!wheel_slot(i+1)&&d.version!=1186))return false;
    }
    return true;
}

static bool exchange(unsigned sequence,const JointFrame cmd[2],Sample *r)
{
    r->enabled=r->valid=0;
    r->us=esp_timer_get_time();
    if (!can_send(CONTROL_A,cmd,8)||!can_send(CONTROL_B,cmd+1,8)) return false;
    unsigned mask=0;
    while(mask!=63) {
        Frame f;
        if (!can_receive(&f,2000) || (unsigned)esp_timer_get_time()-r->us>=2000) return false;
        unsigned i=f.id-FEEDBACK_BASE;
        if (i>=6||f.len!=(wheel_slot(i+1)?4:8)||(f.data[1]>>4)!=(sequence&15)) continue;
        WheelFeedback fb={0};
        memcpy(&fb,f.data,f.len);
        r->angle[i]=fb.encoder.angle_seq&4095;
        if(!wheel_slot(i+1)){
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
    for(int k=0;k<500;k++){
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

void app_main(void)
{
    can_init();
    vTaskDelay(150);
    can_send(STOP_ALL,NULL,0);
    vTaskDelay(25);
    if(!identify()){puts("IDENTITY");return;}
    Sample *log=calloc(N,sizeof(Sample));
    if(!log)return;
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
    printf("READY");angles(&idle);
    Plan p;
    if(!receive_plan(&p))return;
    unsigned last=esp_timer_get_time(),prev=0;
    int n=0,reason=0;
    TickType_t tick=xTaskGetTickCount();
    for(int i=0;i<N;i++){
        uint8_t c;
        while(esp_rom_output_rx_one_char(&c)==0){
            if(c!='K'){reason=1;goto stop;}
            last=esp_timer_get_time();
        }
        if((unsigned)esp_timer_get_time()-last>250000){reason=2;break;}
        unsigned mask=command(&p,i,cmd);
        Sample *r=log+i;
        if(!exchange(i,cmd,r)){reason=3;break;}
        n++;
        /* 四个 TIM2 不同步，每路反馈可能仍是前一拍。 */
        if(r->valid!=15||((r->enabled^mask)&(r->enabled^prev))){reason=4;break;}
        for(int j=0;j<4;j++){
            int k=j+j/2;
            if(abs(offset(r->angle[k],idle.angle[k]))>200||abs(r->speed[j])>900){
                reason=5;goto stop;
            }
        }
        prev=mask;
        vTaskDelayUntil(&tick,2);
    }
stop:
    can_send(STOP_ALL,NULL,0);
    vTaskDelay(30);
    can_flush();
    command(&p,0,cmd);
    bool ok=exchange(0,cmd,&idle)&&idle.enabled==0&&idle.valid==15;
    printf("STOP %d %d %d",n,ok,reason);angles(&idle);
    for(int i=0;i<n;i++){
        Sample *r=log+i;
        printf("D %u %u %u",r->us-log[0].us,r->enabled,r->valid);
        for(int j=0;j<4;j++)printf(" %d",r->speed[j]);
        angles(r);
        if(i%100==0)vTaskDelay(1);
    }
    puts("FINISH");
}
