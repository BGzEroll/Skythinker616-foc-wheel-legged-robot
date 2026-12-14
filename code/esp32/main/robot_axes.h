#pragma once
#include "can.h"
#include "esp_timer.h"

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
    int16_t wheel[2], pitch, rate, ref, duty[2], differential;
} Sample;

static bool identify(void)
{
    for(int i=0;i<SLOT_COUNT;i++){
        unsigned id=uid_address(expected[i]);
        UID uid;
        DeviceInfo d;
        if(!can_identity(id,&uid)||!uid_equal(uid,expected[i])||
           !can_describe(id,DISCOVER,0,&d)||!d.app||d.slot!=i+1||
           !(d.flags&PARAM_READY)||d.version!=1188)return false;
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
#if defined(STAND_VMC_LQI) || defined(ROBOT_CONTROL)
            c.flags=VMC_BALANCE;
#endif
            c.wheel+=j ? r->differential : -r->differential;
            for(int k=0;k<2;k++)
                c.joint[k]=((cmd[j].phase[k]+128)&0xff00)|cmd[j].amplitude[k];
            if(!can_send(j ? CONTROL_B : CONTROL_A,&c,8))return false;
        }
    }else if(!can_send(CONTROL_A,cmd,8)||!can_send(CONTROL_B,cmd+1,8))return false;
    /* 禁驱动读回分两拍，JOINT_FIELD 读取四关节，WHEEL_SPEED 读取两轮。 */
    bool read_wheels=!drive && cmd[0].flags==WHEEL_SPEED;
    unsigned mask=0;
    while(mask!=63) {
        Frame f;
        if (!can_receive(&f,2000) || (unsigned)esp_timer_get_time()-r->us>=2000) return false;
        unsigned i=f.id-FEEDBACK_BASE;
        if(i>=6 || (f.data[1]>>4)!=(sequence&15))continue;
        bool extended=drive || (wheel_slot(i+1)==read_wheels);
        if(f.len!=(extended ? 8 : 4))continue;
        WheelFeedback fb={0};
        memcpy(&fb,f.data,extended ? 8 : 4);
        r->angle[i]=fb.encoder.angle_seq&4095;
        if(wheel_slot(i+1)){
            r->wheel[i/3]=fb.encoder.speed_centi_rad_s;
            r->duty[i/3]=wheel_duty(fb.drive);
            if(drive || read_wheels){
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
