#pragma once
#include "can.h"
#include "esp_timer.h"
#include "control.h"

static bool identify(void)
{
    for(int i=0;i<SLOT_COUNT;i++){
        unsigned id=uid_address(motor_uid[i]);
        UID uid;
        DeviceInfo d;
        if(!can_identity(id,&uid)||!uid_equal(uid,motor_uid[i])||
           !can_describe(id,DISCOVER,0,&d)||!d.app||d.slot!=i+1||
           !(d.flags&PARAM_READY)||d.version!=MOTOR_APP_VERSION)return false;
    }
    return true;
}

/* 500 Hz 的 A、B 两帧共用反馈接收和时限。 */
static bool exchange_frames(unsigned sequence,const void *a,const void *b,Sample *r,uint8_t flags)
{
    r->enabled=r->valid=0;
    r->us=esp_timer_get_time();
    if(!can_send(CONTROL_A,a,8) || !can_send(CONTROL_B,b,8))return false;
    bool combined=flags==UQ_BALANCE || flags==FIXED_BALANCE || flags==VMC_BALANCE;
    bool read_wheels=flags==WHEEL_SPEED;
    unsigned mask=0;
    while(mask!=63) {
        Frame f;
        if (!can_receive(&f,2000) || (unsigned)esp_timer_get_time()-r->us>=2000) return false;
        unsigned i=f.id-FEEDBACK_BASE;
        if(i>=6 || (f.data[1]>>4)!=(sequence&15))continue;
        bool extended=combined || (wheel_slot(i+1)==read_wheels);
        if(f.len!=(extended ? 8 : 4))continue;
        WheelFeedback fb={0};
        memcpy(&fb,f.data,extended ? 8 : 4);
        r->angle[i]=fb.encoder.angle_seq&4095;
        if(wheel_slot(i+1)){
            r->wheel[i/3]=fb.encoder.speed_centi_rad_s;
            r->duty[i/3]=wheel_duty(fb.drive);
            if(combined || read_wheels){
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

static inline bool exchange(unsigned sequence,const JointFrame cmd[2],Sample *r)
{
    return exchange_frames(sequence,cmd,cmd+1,r,cmd[0].flags);
}

static inline bool exchange_uq(unsigned sequence,ControlFrame cmd[2],Sample *r,bool wheels)
{
    for(int j=0;j<2;j++){
        cmd[j].sequence=sequence;
        cmd[j].flags=wheels ? UQ_BALANCE : JOINT_UQ;
        cmd[j].wheel=wheels ? r->ref+(j?r->differential:-r->differential) : 0;
    }
    return exchange_frames(sequence,cmd,cmd+1,r,cmd[0].flags);
}
