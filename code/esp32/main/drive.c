#include <math.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#define ROBOT_CONTROL 1
#include "robot_axes.h"
#include "position_lqi.h"
enum { SETTLE=150 };
#include "leg_control.h"
#include "park.h"
#include "height.h"

/* 与六块板 UID、安装方向和本车低位编码器零点配套。 */
static const Plan plan={
    .phase={65354,38047,37865,31676}, .travel={855,3454,509,3690},
    .amplitude={196,196,196,196}
};

static const char *prepare(Status *s,Sample *idle,int *changed)
{
    if(s->count!=6 || !identify())return "请检查六板在线状态、槽位和版本";
    for(int i=0;i<6;i++){
        Params *p=s->active+i;
        if(!uid_equal(expected[i],s->setup.binding[i]))return "绑定与本车标定不符";
        if(!s->synced[i] || memcmp(p,s->setup.saved+i,sizeof *p))return "请先保存或恢复电机参数";
        if(wheel_slot(i+1) && (!matches_lqr(i+1,expected[i],p) || p->v[P_MECH_DIR]!=1))
            return "轮板参数与平衡标定不符";
    }
    for(int i=0;i<6;i++){
        if(wheel_slot(i+1))continue;
        Params run=s->active[i];
        run.v[P_SF]=0;
        run.v[P_UMAX]=892;
        *changed=i+1;
        if(!transfer_params(s,i,&run))return "关节运行参数回读失败";
    }
    can_flush();
    Sample start;
    for(int k=0;k<60;k++){
        if(drive_target()<0)return "已取消启动";
        JointFrame cmd[2]={{.sequence=k,.flags=JOINT_FIELD},{.sequence=k,.flags=JOINT_FIELD}};
        if(!exchange(k,cmd,idle,false) || idle->enabled || idle->valid!=15)return "关节预检失败";
        if(!k)start=*idle;
        for(int j=0;j<6;j++)if(!wheel_slot(j+1) && abs(offset(idle->angle[j],start.angle[j]))>20)
            return "请等待关节静止";
        vTaskDelay(4);
    }
    return park_aligned(&plan,idle) ? NULL : "请先摆回对角折腿姿态";
}

/* CAN 任务独占总线。网页只改目标，控制周期与请求、连接寿命无关。 */
static const char *control(Status *s,Sample prev)
{
    int origin[4],yaw_origin=0,park_tick=-1;
    float heading=0,integral[4]={0};
    PositionLoop position={0};
    WheelHistory history={0};
    Balance feedback={0};
    Height height={0};
    DriveStatus *d=&s->drive;
    for(int i=0;;i++){
        int goal=drive_target();
        if(goal==DRIVE_ESTOP)return "已立即停机";
        if(goal==DRIVE_STOP && !height.age && i>=PARK_FINISH && park_tick<0)park_tick=i;
        bool down=park_tick>=0;
        int k=down?i-park_tick:i;
        if(down && k>=PARK_FINISH)return NULL;
        Attitude a;
        balance_read(&a);
        Sample r={.pitch=lroundf(a.pitch*5729.58f),.rate=lroundf(a.rate*5729.58f)};
        if(a.samples<=IMU_ZERO)return "姿态数据不可用";
        if(fabsf(a.roll)>.51f || r.pitch< -6100 || r.pitch>2800 ||
           (!down && i>=PARK_TRANSFER && (fabsf(a.roll)>.20f || abs(r.pitch)>3000)))
            return "姿态超出起停范围";
        if(!k){
            for(int j=0;j<4;j++)origin[j]=extension(&plan,&prev,j);
            memset(integral,0,sizeof integral);
            heading=park_heading(&a);
        }
        JointFrame cmd[2]={{.flags=JOINT_FIELD},{.flags=JOINT_FIELD}};
        bool folding=down || i<PARK_FINISH;
        if(folding){
            if(!park_step(k,down,origin,&plan,&prev,&r,cmd,integral))return "折展关节超出工作范围";
        }else{
            for(int j=0;j<4;j++){
                int q=extension(&plan,&prev,j);
                if(q< -36 || q>(height.age?870:36) || abs(prev.speed[j])>250)
                    return "平衡关节超出工作范围";
            }
            if(i>=PARK_TRANSFER+2000 && !height_step(&height,goal<0?0:goal,&plan,&prev,cmd,&position))
                return "VMC 解算失败";
        }
        bool steering=down || i<PARK_FINISH+200;
        if(steering)park_steer(&r,&a,heading,k,down);
        bool balancing=i>=PARK_TRANSFER && (!down || k<PARK_LAND);
        if(balancing)wheel_output(&r,feedback.reference,&history,steering,&yaw_origin);
        if(!exchange(i,cmd,&r,true))return "CAN 反馈超时";
        if(r.valid!=63)return "电机反馈无效";
        if((!down || balancing) && i>=PARK_TRANSFER-10 &&
           !wheel_feedback(&feedback,&history,&position,&r,&a,folding,down?k:PARK_END-i) &&
           i>=PARK_TRANSFER-1)return "轮速与姿态时间未对齐";
        prev=r;
        d->ticks=i+1;
        d->enabled=r.enabled;
        if(i%25==0){
            d->phase=down?DRIVE_PARK:i<PARK_FINISH?DRIVE_RISE:goal<0?DRIVE_RETURN:DRIVE_BALANCE;
            d->target=goal<0?0:goal;
            for(int j=0;j<2;j++)d->mm[j]=1000*height.extension[j];
            s->message=down?"正在折腿":i<PARK_FINISH?"正在起立":goal<0?"正在收腿":"自主平衡";
            motor_publish();
        }
        if(!period_wait())d->overruns++;
    }
}

void drive_run(Status *s)
{
    int changed=0;
    Sample idle={0};
    can_send(STOP_ALL,NULL,0);
    vTaskDelay(25);
    const char *error=prepare(s,&idle,&changed);
    if(!error){
        period_start();
        error=control(s,idle);
        period_stop();
    }
    can_send(STOP_ALL,NULL,0);
    vTaskDelay(30);
    can_flush();
    JointFrame zero[2]={{.flags=JOINT_FIELD},{.flags=JOINT_FIELD}};
    bool off=exchange(0,zero,&idle,false) && !idle.enabled && idle.valid==15;
    if(!error && !park_aligned(&plan,&idle))error="折腿未到位";
    zero[0]=zero[1]=(JointFrame){.sequence=1,.flags=WHEEL_SPEED};
    s->drive.off=exchange(1,zero,&idle,false) && !idle.enabled && idle.valid==48 && off;
    if(s->drive.off)s->drive.enabled=0;
    for(int i=0;i<changed;i++)
        if(!wheel_slot(i+1) && !transfer_params(s,i,s->setup.saved+i))error="关节参数恢复失败";
    if(!s->drive.off)error="六轴断驱回读失败";
    s->drive.phase=error?DRIVE_FAULT:DRIVE_IDLE;
    s->message=error?error:"已折腿停车";
}
