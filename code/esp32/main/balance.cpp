#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/i2c_master.h"
#include "balance.h"

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t mpu;
static bool read_bytes(uint8_t reg,uint8_t *dst,int n)
{
    return i2c_master_transmit_receive(mpu,&reg,1,dst,n,5)==ESP_OK;
}

static int word(const uint8_t *p){return (int16_t)((p[0]<<8)|p[1]);}
static QueueHandle_t latest;

static void imu_task(void *arg)
{
    i2c_master_bus_config_t cfg={.i2c_port=0,.sda_io_num=GPIO_NUM_21,.scl_io_num=GPIO_NUM_22,
        .clk_source=I2C_CLK_SRC_DEFAULT,.glitch_ignore_cnt=7,.flags={.enable_internal_pullup=true}};
    i2c_device_config_t dev={.dev_addr_length=I2C_ADDR_BIT_LEN_7,.device_address=0x68,.scl_speed_hz=400000};
    if(i2c_new_master_bus(&cfg,&bus)!=ESP_OK || i2c_master_bus_add_device(bus,&dev,&mpu)!=ESP_OK){
        vTaskDelete(NULL);
        return;
    }
    /* PLL、1 kHz / 5、DLPF 约 42 Hz、±500 °/s、±4 g。 */
    const uint8_t wake[]={0x6b,1,0},config[]={0x19,4,3,8,8};
    uint8_t id;
    /* RAM 试验后 ESP 单独复位，MPU 仍供电。首读失败时清总线再读一次。 */
    bool ok=read_bytes(0x75,&id,1);
    if(!ok){
        i2c_master_bus_reset(bus);
        ok=read_bytes(0x75,&id,1);
    }
    if(!ok || id!=0x68 || i2c_master_transmit(mpu,wake,sizeof wake,10)!=ESP_OK){
        vTaskDelete(NULL);
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    if(i2c_master_transmit(mpu,config,sizeof config,10)!=ESP_OK){
        vTaskDelete(NULL);
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    TickType_t tick=xTaskGetTickCount();
    Attitude a={};
    for(;;){
        uint8_t raw[14];
        if(read_bytes(0x3b,raw,sizeof raw)){
            uint32_t now=esp_timer_get_time();
            float dt=(now-a.stamp)*1e-6f;
            a.stamp=now;
            /* WROOM，黄色插头朝车尾，车体前、左、上暂取 -X、-Y、Z。 */
            float acc[3],gyro[3];
            for(int j=0;j<3;j++){
                int sign=j==2?1:-1;
                acc[j]=sign*word(raw+2*j)/8192.f;
                gyro[j]=sign*word(raw+8+2*j)*(.01745329252f/65.5f);
            }
            attitude_update(&a,acc,gyro,dt);
            xQueueOverwrite(latest,&a);
        }
        vTaskDelayUntil(&tick,pdMS_TO_TICKS(1000/IMU_HZ));
    }
}

void balance_start(void)
{
    latest=xQueueCreate(1,sizeof(Attitude));
    xTaskCreatePinnedToCore(imu_task,"mpu6050",4096,NULL,20,NULL,1);
}

void balance_read(Attitude *a)
{
    if(!xQueuePeek(latest,a,0) || (uint32_t)esp_timer_get_time()-a->stamp>15000)*a=Attitude{};
}
