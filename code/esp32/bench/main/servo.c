/* 六板 0x47 低速联调，仅从 RAM 运行。四关节幅值始终为零。 */
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_rom_serial_output.h"
#include "robot_axes.h"

static const int steps[]={0,10,-10,0,25,-25,0,50,-50,0,10,-10,0};
enum { HOLD=110, N=HOLD*sizeof(steps)/sizeof(steps[0]) };
static struct {
    unsigned us;
    uint16_t angle[2];
    int16_t speed[2], duty[2];
} rows[N];

static bool off(void)
{
    can_send(STOP_ALL,NULL,0);
    vTaskDelay(30);
    can_flush();
    Sample r={0};
    JointFrame zero[2]={{.flags=JOINT_FIELD},{.flags=JOINT_FIELD}};
    if(!exchange(0,zero,&r,0) || r.enabled || r.valid!=15)return false;
    zero[0]=zero[1]=(JointFrame){.sequence=1,.flags=WHEEL_SPEED};
    return exchange(1,zero,&r,0) && !r.enabled && r.valid==48;
}

static bool stats(void)
{
    for(int j=0;j<SLOT_COUNT;j++){
        unsigned id=uid_address(motor_uid[j]);
        for(uint16_t key=0;key<MOTOR_STATS;key++){
            if(key==6)continue;
            Frame f;
            uint32_t data[2];
            if(!can_request(id,WHEEL_QUERY,&key,2,WHEEL_DATA,&f))return false;
            memcpy(data,f.data,sizeof data);
            printf("Q %d %u %lu %lu\n",j+1,key,data[0],data[1]);
        }
    }
    return true;
}

void app_main(void)
{
    can_init();
    vTaskDelay(150);
    if(!stats() || !identify() || !off()){puts("PREFLIGHT");return;}
    puts("SERVO_READY");
    uint8_t c=0;
    for(int i=0;i<500;i++){
        if(esp_rom_output_rx_one_char(&c)==0)break;
        vTaskDelay(10);
    }
    if(c!='V')return;
    JointFrame zero[2]={0};
    Sample r={0};
    unsigned last=esp_timer_get_time(),peak=0;
    TickType_t tick=xTaskGetTickCount();
    int i=0;
    for(;i<N;i++){
        while(esp_rom_output_rx_one_char(&c)==0){
            if(c!='K')goto stop;
            last=esp_timer_get_time();
        }
        if((unsigned)esp_timer_get_time()-last>250000)break;
        r.ref=steps[i/HOLD];
        if(!exchange(i,zero,&r,VMC_BALANCE) || r.valid!=63 || (r.enabled&15) ||
           (i>=2 && r.enabled!=48))break;
        unsigned elapsed=(unsigned)esp_timer_get_time()-r.us;
        if(elapsed>peak)peak=elapsed;
        rows[i].us=r.us;
        for(int j=0;j<2;j++){
            if(abs(r.wheel[j])>200 || abs(r.duty[j])>120)goto stop;
            rows[i].angle[j]=r.angle[2+3*j];
            rows[i].speed[j]=r.wheel[j];
            rows[i].duty[j]=r.duty[j];
        }
        vTaskDelayUntil(&tick,2);
    }
stop:
    printf("STOP %d %d %u\n",i,off(),peak);
    stats();
    for(int n=0;n<i;n++){
        printf("D %u %d",rows[n].us-rows[0].us,steps[n/HOLD]);
        for(int j=0;j<2;j++)
            printf(" %u %d %d",rows[n].angle[j],rows[n].speed[j],rows[n].duty[j]);
        putchar('\n');
    }
    puts("FINISH");
}
