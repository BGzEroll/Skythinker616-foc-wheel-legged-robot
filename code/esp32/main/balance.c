#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "balance.h"

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t mpu;
static bool read_bytes(uint8_t reg,uint8_t *dst,int n)
{
    return i2c_master_transmit_receive(mpu,&reg,1,dst,n,5)==ESP_OK;
}

void balance_begin(Balance *b)
{
    *b=(Balance){0};
    if(!bus){
        i2c_master_bus_config_t cfg={.i2c_port=0,.sda_io_num=21,.scl_io_num=22,
            .clk_source=I2C_CLK_SRC_DEFAULT,.glitch_ignore_cnt=7,.flags.enable_internal_pullup=true};
        if(i2c_new_master_bus(&cfg,&bus)!=ESP_OK)return;
    }
    if(!mpu){
        i2c_device_config_t dev={.dev_addr_length=I2C_ADDR_BIT_LEN_7,.device_address=0x68,.scl_speed_hz=400000};
        if(i2c_master_bus_add_device(bus,&dev,&mpu)!=ESP_OK)return;
    }
    uint8_t id;
    if(!read_bytes(0x75,&id,1)||id!=0x68)return;
    /* PLL、1 kHz 采样、DLPF 约 94 Hz、±500 °/s、±4 g。 */
    const uint8_t wake[]={0x6b,1,0}, config[]={0x19,0,2,8,8};
    if(i2c_master_transmit(mpu,wake,sizeof wake,10)!=ESP_OK)return;
    vTaskDelay(50);
    if(i2c_master_transmit(mpu,config,sizeof config,10)!=ESP_OK)return;
    vTaskDelay(20);
    b->id=id;
}

static int word(const uint8_t *p){return (int16_t)((p[0]<<8)|p[1]);}

void balance_imu(Balance *b)
{
    if(!b->id)return;
    uint8_t raw[14];
    if(!read_bytes(0x3b,raw,14)){b->id=0;return;}
    float x=word(raw)/8192.f,y=word(raw+2)/8192.f,z=word(raw+4)/8192.f;
    /* WROOM 改版。按接插件朝车尾推算，车体前、左、上暂取 -X、-Y、Z。
       在实车定向倾斜验证前只预览。 */
    float gyro=-word(raw+10)*(.01745329252f/65.5f);
    b->accel_norm=sqrtf(x*x+y*y+z*z);
    float pitch=atan2f(x,hypotf(y,z));
    b->roll=atan2f(-y,z);
    if(++b->samples<=200){
        b->bias+=(gyro-b->bias)/b->samples;
        b->pitch+=(pitch-b->pitch)/b->samples;
    }else{
        b->rate=gyro-b->bias;
        b->pitch+=.002f*b->rate;
        if(fabsf(b->accel_norm-1)<.12f)b->pitch+=.008f*(pitch-b->pitch);
    }
}

/* 禁驱动采样，前一拍真正下发的是零。未确认的轮方向不参与反馈。 */
void balance_preview(Balance *b,const int *angles,const int *speeds,const int *signs)
{
    if(!b->id||b->samples<=200)return;
    float angle=0,speed=0;
    for(int j=0;j<2;j++){
        int i=2+3*j;
        if(b->evaluations)b->wheel_sum[j]+=((angles[i]-b->wheel_prev[j]+2048)&4095)-2048;
        b->wheel_prev[j]=angles[i];
        angle+=signs[j]*b->wheel_sum[j]*(3.14159265f/4096);
        speed+=signs[j]*speeds[i]*.005f;
    }
    b->reference=fixed_lqr(.103720954f,angle,speed,b->pitch,b->rate,0);
    b->evaluations++;
}
