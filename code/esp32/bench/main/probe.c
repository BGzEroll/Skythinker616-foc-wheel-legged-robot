/* ESP32 仅 RAM 架空采集。采完先停机，再通过串口回放。 */
#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_rom_serial_output.h"
#include "esp_timer.h"
#include "can.h"

enum { N = 3500, PERIOD_US = 2000 };
static const unsigned ids[] = {0xf0756f, 0xed6597};
typedef struct {
    unsigned us;
    int16_t ref;
    uint16_t latency;
    WheelFeedback fb;
} Row;

/* 架空分级测试。平台间阶跃不超过 10 rad/s。末尾从静止给单帧指令，
 * 每次间隔 300 ms，测试调制峰值，不持续请求最高轮速。 */
static int bus_reference(int i)
{
    int t=i%1750, sign=i<1750 ? 1 : -1;
    int ref=0;
    if (t>=100 && t<200) ref=200;
    if (t>=200 && t<350) ref=600;
    if (t>=350 && t<500) ref=1400;
    if (t>=500 && t<750) ref=2400;
    if (t>=750 && t<1150) ref=(1150-t)*6;
    if (t==1250) ref=1200;
    if (t==1400) ref=2000;
    if (t==1550) ref=3000;
    return sign*ref;
}

static int reference(int i, bool cruise)
{
    if (cruise) {
        /* 保持相同电压上限，单向 3.5 s，含正反转之间的停顿。 */
        int t=i%1750, sign=i<1750 ? 1 : -1;
        if (t<100) return 0;
        if (t<469) return sign*(t-100)*2;
        if (t<869) return sign*738;
        if (t<1000) return sign*(738+(t-869)*2);
        if (t<1200) return sign*1000;
        if (t<1700) return sign*(1700-t)*2;
        return 0;
    }
    /* 前 3 s 用于辨识，后 4 s 独立验证 1~20 Hz 正弦扫频。 */
    static const int steps[] = {0,200,400,0,-200,-400,0,50,-50,300,-300,0};
    if (i < 1500) return steps[i/125];
    float t = (i - 1500) * .002f;
    return lroundf(180 * sinf(6.2831853f * (t + 2.375f*t*t)));
}

static bool exchange(int k, int i, bool enable, Row *row)
{
    ControlFrame frame[2] = {{.sequence=i},{.sequence=i}};
    frame[k].flags = WHEEL_SPEED | (enable ? CONTROL_ENABLE : 0);
    frame[k].wheel = row->ref;
    unsigned start = esp_timer_get_time();
    row->us = start;
    if (!can_send(CONTROL_A, frame, 8) || !can_send(CONTROL_B, frame+1, 8)) return false;
    Frame f;
    while ((unsigned)esp_timer_get_time() - start < PERIOD_US && can_receive(&f,PERIOD_US)) {
        if (f.id != FEEDBACK_BASE+2+3*k || f.len != 8 || f.data[1]>>4 != (i&15)) continue;
        memcpy(&row->fb,f.data,8);
        row->latency = f.stamp - start;
        return true;
    }
    return false;
}

void measure_period(void);

static bool query(int k, uint16_t key, uint32_t data[2])
{
    Frame f;
    if (!can_request(ids[k],WHEEL_QUERY,&key,2,WHEEL_DATA,&f)) return false;
    memcpy(data,f.data,8);
    return true;
}

void statistics(int k)
{
    for (int j=0; j<9; ++j) {
        if (j==6) continue;
        uint32_t d[2];
        if (!query(k,j,d)) { puts("NO STATS"); return; }
        printf("Q %d %d %lu %lu\n",k,j,d[0],d[1]);
    }
}

static void trace(int k)
{
    uint32_t d[2];
    for (int i=0; i<768; ++i) {
        if (!query(k,16+i,d)) return;
        printf("R %lu %lu %d %lu\n",d[0]&65535,d[0]>>16,4*(int16_t)d[1],d[1]>>16);
    }
}

void app_main(void)
{
    can_init();
    vTaskDelay(150);
    int k=-1;
    for (int j=0; j<2; ++j) {
        DeviceInfo d;
        UID u;
        if (!can_identity(ids[j],&u) || !can_describe(ids[j],DISCOVER,0,&d)) return;
        printf("S %d %u %u %u %u\n",j,d.app,d.slot,d.boot,d.version);
        if (!d.app || d.slot != 3+3*j || d.boot != 3) return;
        if (d.version==1154) {
            if (k!=-1) { measure_period(); return; }
            k=j;
        }
    }
    if (k<0) return;
    Row *log = calloc(N,sizeof(Row));
    if (!log) { puts("NO RAM"); return; }
    statistics(k);
    int first=0;
    Row off={0};
    for (int i=0; i<50; i++) {
        if (!exchange(k,i,false,&off)) {puts("NO FEEDBACK");return;}
        int a=off.fb.encoder.angle_seq & 4095;
        if (!i) first=a;
        if (wheel_status(off.fb.drive)!=1 || ((a-first+12)&4095)>24) return;
        vTaskDelay(8);
    }
    uint32_t scratch[2];
    printf("READY%d\n",k);
    uint8_t c=0;
    for (int i=0; i<500; ++i) {
        if (esp_rom_output_rx_one_char(&c)==0) break;
        vTaskDelay(10);
    }
    bool cruise = c=='H'+k;
    bool bus = c=='B'+k;
    if (!bus && !cruise && c!='L'+k) return;
    if (!cruise && !query(k,6,scratch)) return;
    unsigned last=esp_timer_get_time();
    TickType_t tick=xTaskGetTickCount();
    int n=0;
    for (; n<N; n++) {
        while (esp_rom_output_rx_one_char(&c)==0) {
            if (c!='K') goto stop;
            last=esp_timer_get_time();
        }
        if ((unsigned)esp_timer_get_time()-last>250000) break;
        int t=n%1750;
        log[n].ref=bus ? bus_reference(n) : reference(n,cruise);
        if (bus && t>=1250 && log[n].ref && abs(log[n-1].fb.encoder.speed_centi_rad_s)>150) break;
        if (!exchange(k,n,true,log+n)) break;
        if (n>2 && wheel_status(log[n].fb.drive)!=129) break;
        if (bus) {
            int speed=log[n].fb.encoder.speed_centi_rad_s;
            if (abs(speed)>2800 || (t<1250 && abs(wheel_duty(log[n].fb.drive))>600)) break;
            if ((t==190 || t==340 || t==490 || t==740) && abs(speed-log[n].ref)>150) break;
        }
        /* 等斜坡越过 +2 rad/s 再预约，首次 +7.38 rad/s 触发。 */
        if (cruise && n==320 && !query(k,6,scratch)) break;
        vTaskDelayUntil(&tick,pdMS_TO_TICKS(2));
    }
stop:
    can_send(STOP_ALL,NULL,0);
    vTaskDelay(30);
    bool ok=exchange(k,0,false,&off);
    printf("STOP %d %d %d\n",n,ok,wheel_status(off.fb.drive));
    statistics(k);
    trace(k);
    for (int i=0; i<n; i++) {
        if (i % 128 == 0) vTaskDelay(1);
        Row r=log[i];
        printf("D %u %d %u %d %d %d %u %u\n",r.us-log[0].us,r.ref,
            r.fb.encoder.angle_seq & 4095,r.fb.encoder.speed_centi_rad_s,
            wheel_integral(r.fb.drive),wheel_duty(r.fb.drive),wheel_status(r.fb.drive),r.latency);
    }
    puts("FINISH");
    free(log);
}
