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

/* mode 为零时发送原始关节帧，非零时按所选联合帧格式打包轮速与关节。 */
static bool exchange(unsigned sequence,const JointFrame cmd[2],Sample *r,uint8_t mode)
{
    r->enabled=r->valid=0;
    r->us=esp_timer_get_time();
    if(mode){
        for(int j=0;j<2;j++){
            ControlFrame c={.sequence=sequence,.flags=mode,.wheel=r->ref};
            c.wheel+=j ? r->differential : -r->differential;
            for(int k=0;k<2;k++)
                c.joint[k]=((cmd[j].phase[k]+128)&0xff00)|cmd[j].amplitude[k];
            if(!can_send(j ? CONTROL_B : CONTROL_A,&c,8))return false;
        }
    }else if(!can_send(CONTROL_A,cmd,8)||!can_send(CONTROL_B,cmd+1,8))return false;
    /* 禁驱动读回分两拍，JOINT_FIELD 读取四关节，WHEEL_SPEED 读取两轮。 */
    bool read_wheels=!mode && cmd[0].flags==WHEEL_SPEED;
    unsigned mask=0;
    while(mask!=63) {
        Frame f;
        if (!can_receive(&f,2000) || (unsigned)esp_timer_get_time()-r->us>=2000) return false;
        unsigned i=f.id-FEEDBACK_BASE;
        if(i>=6 || (f.data[1]>>4)!=(sequence&15))continue;
        bool extended=mode || (wheel_slot(i+1)==read_wheels);
        if(f.len!=(extended ? 8 : 4))continue;
        WheelFeedback fb={0};
        memcpy(&fb,f.data,extended ? 8 : 4);
        r->angle[i]=fb.encoder.angle_seq&4095;
        if(wheel_slot(i+1)){
            r->wheel[i/3]=fb.encoder.speed_centi_rad_s;
            r->duty[i/3]=wheel_duty(fb.drive);
            if(mode || read_wheels){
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
