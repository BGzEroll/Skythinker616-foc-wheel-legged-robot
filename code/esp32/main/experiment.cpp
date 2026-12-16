#include <stdio.h>
#include <stdlib.h>
#include <atomic>
using std::atomic_uint;
using std::atomic_bool;
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "profile.h"

/* 只在 CAN 任务中采集，停机后 HTTP 任务读取。分块避免 Wi-Fi 堆碎片。 */
constexpr int BLOCK=250;
static Row *rows[N/BLOCK];
static uint32_t trace[768][2];
static atomic_bool cancel;
static atomic_uint last;

void heartbeat(void) { last=(unsigned)esp_timer_get_time(); }
void stop_test(void) { cancel=true; }

void prepare_test(void)
{
    cancel=false;
    heartbeat();
}

static Row *row(int i) { return &rows[i/BLOCK][i%BLOCK]; }

int format_row(int i, bool dma, char *dst)
{
    if (dma) {
        uint32_t *d=trace[i];
        return sprintf(dst,"%lu,%lu,%d,%lu\n",d[0]&65535,d[0]>>16,4*(int16_t)d[1],d[1]>>16);
    }
    Row r=*row(i);
    return sprintf(dst,"%u,%d,%u,%d,%d,%d,%u,%u\n",r.us-row(0)->us,r.ref,
        r.fb.encoder.angle_seq&4095,r.fb.encoder.speed_centi_rad_s,
        wheel_integral(r.fb.drive),wheel_duty(r.fb.drive),wheel_status(r.fb.drive),r.latency);
}

static bool query(unsigned id, uint16_t key, uint32_t data[2])
{
    Frame f;
    if (!can_request(id,WHEEL_QUERY,&key,2,WHEEL_DATA,&f)) return false;
    memcpy(data,f.data,8);
    return true;
}

static bool stats(unsigned id, uint32_t data[MOTOR_STATS][2])
{
    for (int i=0;i<MOTOR_STATS;i++)
        if (i!=6 && !query(id,i,data[i])) return false;
    return true;
}

static const char *run(Status *s, int k, unsigned id)
{
    bool bus=s->profile==2, cruise=s->profile==1;
    int first=0;
    Row off={};
    for (int i=0;i<50;i++) {
        if (cancel) return "已取消";
        if (!exchange(k,i,false,&off)) return "预检反馈超时";
        int a=off.fb.encoder.angle_seq&4095;
        if (!i) first=a;
        if (wheel_status(off.fb.drive)!=1 || ((a-first+12)&4095)>24) return "预检未静止或传感器异常";
        vTaskDelay(8);
    }
    uint32_t scratch[2];
    if (!stats(id,s->stats[0]) || (!cruise && !query(id,6,scratch))) return "诊断超时";
    period_start();
    for (int n=0;n<N;n++) {
        if (cancel) return "实验已停止";
        if ((unsigned)esp_timer_get_time()-last>750000) return "心跳超时";
        int t=n%1750;
        Row *r=row(n);
        r->ref=bus ? bus_reference(n) : reference(n,cruise);
        if (bus && t>=1250 && r->ref && abs(row(n-1)->fb.encoder.speed_centi_rad_s)>150)
            return "脉冲前未静止";
        if (!exchange(k,n,true,r)) return "轮速反馈超时";
        s->rows++;
        if (n>2 && wheel_status(r->fb.drive)!=129) return "驱动状态异常";
        if (bus) {
            int speed=r->fb.encoder.speed_centi_rad_s;
            if (abs(speed)>2800 || (t<1250 && abs(wheel_duty(r->fb.drive))>600))
                return "分级试验超过阈值";
            if ((t==190 || t==340 || t==490 || t==740) && abs(speed-r->ref)>150)
                return "平台速度未跟随";
        }
        if (cruise && n==320 && !query(id,6,scratch)) return "记录触发失败";
        if (n%100==0) motor_publish();
        if (!period_wait()) return "控制定时超期";
    }
    return "实验完成";
}

void experiment(Status *s, const Job *j)
{
    int i=j->slot-1, k=j->slot==6;
    unsigned id=uid_address(j->target[0]);
    s->test_slot=j->slot;
    s->profile=j->profile;
    s->stopped=false;
    s->rows=s->dma_rows=0;
    memset(s->stats,0,sizeof s->stats);
    s->message="实验预检";
    motor_publish();
    for (int b=0;b<N/BLOCK;b++) {
        if (!rows[b]) rows[b]=static_cast<Row *>(malloc(BLOCK*sizeof(Row)));
        if (!rows[b]) { s->message="采集内存不足"; return; }
    }
    if (!s->synced[i] || !s->active[i].v[P_DIR] ||
        !uid_equal(s->setup.binding[i],j->target[0])) { s->message="轮板未同步或未标定"; return; }
    can_flush();
    s->message="架空实验中";
    const char *result=run(s,k,id);
    can_send(STOP_ALL,NULL,0);
    period_stop();
    vTaskDelay(30);
    Row off={};
    s->stopped=exchange(k,0,false,&off) && wheel_status(off.fb.drive)==1;
    s->message=s->stopped ? result : "未确认驱动关闭";
    motor_publish();
    if (s->stopped && stats(id,s->stats[1]) && s->rows==N && s->stats[1][5][1]==768) {
        for (int n=0;n<768;n++)
            if (!query(id,16+n,trace[n])) return;
        s->dma_rows=768;
    }
}
