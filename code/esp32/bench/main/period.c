#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "can.h"
#include <stdio.h>

/* 全程禁用输出，四个关节槽位仅用于本次通信测量，不写 NVS。 */
static const unsigned ids[] = {0x3291a2,0x7e406c,0xf0756f,0xa86375,0x8d3877,0xed6597};
enum { GROUPS = 1000 };
static unsigned start[GROUPS], elapsed[GROUPS], mask[GROUPS];

static void collect(int i)
{
    Frame f;
    while (can_receive(&f,0)) {
        unsigned slot=f.id-FEEDBACK_BASE;
        if (slot>=6 || f.len!=(slot%3==2 ? 8 : 4)) continue;
        int j=i-((i-(f.data[1]>>4))&15);
        if (j<0 || f.stamp<start[j]) continue;
        mask[j] |= 1u<<slot;
        elapsed[j] = f.stamp-start[j];
    }
}

static void run(unsigned period)
{
    memset(mask,0,sizeof(mask));
    can_flush();
    unsigned next=esp_timer_get_time();
    for (int i=0; i<GROUPS; i++) {
        ControlFrame cmd={.sequence=i,.flags=WHEEL_SPEED};
        while ((int)(esp_timer_get_time()-next)<0) collect(i-1);
        start[i]=esp_timer_get_time();
        if (!can_send(CONTROL_A,&cmd,8) || !can_send(CONTROL_B,&cmd,8)) return;
        next+=period;
    }
    vTaskDelay(5);
    collect(GROUPS-1);
    unsigned full=0, timely=0, worst=0, sum=0;
    for (int i=0; i<GROUPS; i++) {
        if (mask[i]!=63) continue;
        full++;
        timely+=elapsed[i]<period;
        sum+=elapsed[i];
        if (worst<elapsed[i]) worst=elapsed[i];
    }
    printf("CAN %u %u %u %u %u %u\n",period,start[GROUPS-1]-start[0],full,timely,sum,worst);
}

void statistics(int k);

void measure_period(void)
{
    DeviceInfo d;
    for (int i=0;i<6;i++) {
        if (!can_describe(ids[i],DISCOVER,0,&d) || !d.app || d.version!=(i%3==2?1154:1024)) return;
    }
    for (int i=0;i<6;i++) {
        if (!can_describe(ids[i],ASSIGN_SLOT,i+1,&d) || d.slot!=i+1) return;
    }
    statistics(0); statistics(1);
    for (int i=0;i<3;i++) {
        run(2000);
        run(1250);
        run(1000);
    }
    statistics(0); statistics(1);
    for (int i=0;i<6;i++) {
        if (i%3!=2) can_describe(ids[i],ASSIGN_SLOT,0,&d);
    }
    puts("END_CAN");
}
