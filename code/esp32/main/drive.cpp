#include <math.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "robot_axes.h"
#include "park.h"
#include "rover.h"
#include <algorithm>

static const char *prepare(Status *s,Sample *idle,int *changed)
{
    if(s->count!=SLOT_COUNT || !identify())return "请检查六板在线状态、槽位和版本";
    for(int i=0;i<SLOT_COUNT;i++){
        Params *p=s->active+i;
        if(!uid_equal(motor_uid[i],s->setup.binding[i]))return "绑定与本车标定不符";
        if(!s->synced[i] || memcmp(p,s->setup.saved+i,sizeof *p))return "请先保存或恢复电机参数";
        if(wheel_slot(i+1) && (!matches_lqr(i+1,motor_uid[i],p) || p->v[P_MECH_DIR]!=1))
            return "轮板参数与平衡标定不符";
    }
    for(int i=0;i<SLOT_COUNT;i++){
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
        JointFrame cmd[2]={{.sequence=(uint8_t)k,.flags=JOINT_FIELD},{.sequence=(uint8_t)k,.flags=JOINT_FIELD}};
        if(!exchange(k,cmd,idle) || idle->enabled || idle->valid!=15)return "关节预检失败";
        if(!k)start=*idle;
        for(int j=0;j<SLOT_COUNT;j++)if(!wheel_slot(j+1) && abs(offset(idle->angle[j],start.angle[j]))>20)
            return "请等待关节静止";
        vTaskDelay(4);
    }
    return s->drive.align_only || park_aligned(&joints,idle) ? NULL : "请先摆回对角折腿姿态";
}

// 仅在双膝已经支撑时收拢两根自由臂。单独请求，完成后断驱，不转入起立。
static const char *align_park(Sample prev)
{
    int origin[4];
    for(int j=0;j<4;j++)origin[j]=extension(&joints,&prev,j);
    for(int i=0;i<425;i++){
        Attitude a;
        balance_read(&a);
        if(drive_target()<0)return "已取消归位";
        if(a.samples<=IMU_ZERO || uint32_t(esp_timer_get_time()-a.stamp)>15000 ||
           fabsf(a.pitch)>.18f || fabsf(a.roll)>.18f)return "双膝支撑姿态异常";
        ControlFrame cmd[2]={};
        for(int j=0;j<4;j++){
            int q=extension(&joints,&prev,j);
            bool support=j==1 || j==2;
            if(abs(q-parked[j])>(support?90:195) || abs(prev.speed[j])>240)
                return "不在折腿归位范围内";
            if(support)continue;
            float error=origin[j]+(parked[j]-origin[j])*smooth(i/300.f)-q;
            float v=symmetric(.028f*error+.0035f*prev.speed[j],1.8f);
            cmd[j/2].joint[j%2]=4*lroundf(v*smooth((425-i)/60.f)/.030f);
        }
        if(!exchange_uq(i,cmd,&prev,false) || prev.valid!=15)return "归位反馈异常";
        if(!period_wait())return "归位周期超时";
    }
    return nullptr;
}

/* CAN 任务独占总线。网页只改目标，控制周期与请求、连接寿命无关。 */
static const char *control(Status *s,Sample prev)
{
    int origin[4],park_tick=-1;
    float heading=0,integral[4]={};
    rover::Controller controller;
    Height height={};
    int speeds[4][5]={0},sum[4]={};
    DriveStatus *d=&s->drive;
    for(int i=0;;i++){
        unsigned start=esp_timer_get_time();
        int goal=drive_target();
        if(goal==DRIVE_ESTOP)return "已立即停机";
        if(d->park_after_s && unsigned(i)>=500*d->park_after_s)goal=DRIVE_STOP;
        if(goal==DRIVE_STOP && controller.stopped() && !height.age && i>=PARK_FINISH && park_tick<0)park_tick=i;
        bool down=park_tick>=0;
        int k=down?i-park_tick:i;
        if(down && k>=PARK_FINISH)return NULL;
        Attitude a;
        balance_read(&a);
        Sample r={.pitch=int16_t(lroundf(a.pitch*5729.58f)),.rate=int16_t(lroundf(a.rate*5729.58f))};
        if(a.samples<=IMU_ZERO)return "姿态数据不可用";
        if(fabsf(a.roll)>.51f || r.pitch< -6100 || r.pitch>2800 ||
           (!down && i>=PARK_TRANSFER && (fabsf(a.roll)>.20f || abs(r.pitch)>3000)))
            return "姿态超出起停范围";
        if(!k){
            for(int j=0;j<4;j++)origin[j]=extension(&joints,&prev,j);
            memset(integral,0,sizeof integral);
            heading=park_heading(&a);
        }
        ControlFrame cmd[2]={};
        bool folding=down || i<PARK_FINISH;
        if(folding){
            if(!park_step(k,down,origin,&joints,&prev,&r,cmd,integral))return "折展关节超出工作范围";
        }else{
            for(int j=0;j<4;j++){
                int q=extension(&joints,&prev,j);
                if(abs(prev.speed[j])>d->peak_speed){
                    d->peak_speed=abs(prev.speed[j]);
                    d->peak_slot=j+1+j/2;
                }
                if(q< -36 || q>(height.age?870:36))return "平衡关节位置超出工作范围";
                /* 500 Hz 连续五拍的绝对速度均值。保留单拍峰值供区分碰撞与持续运动。 */
                sum[j]+=abs(prev.speed[j])-speeds[j][i%5];
                speeds[j][i%5]=abs(prev.speed[j]);
                if(sum[j]>d->peak_mean)d->peak_mean=sum[j];
                if(sum[j]>5*250)return "平衡关节速度超出工作范围";
            }
            if(i>=PARK_TRANSFER+2000 && !height_step(&height,goal<0?0:goal,&joints,&prev,cmd,&a,drive_level() && goal>=0,&controller.legs))
                return "VMC 解算失败";
        }
        bool steering=down || i<PARK_FINISH+200;
        if(steering)park_steer(&r,&a,heading,k,down);
        bool balancing=i>=PARK_TRANSFER && (!down || k<PARK_LAND);
        if(balancing)controller.output(r,steering,*d);
        if(!exchange_uq(i,cmd,&r,true))return "CAN 反馈超时";
        unsigned received=esp_timer_get_time();
        if(r.valid!=63){
            d->invalid_mask=63^r.valid;
            return "电机反馈无效";
        }
        if((!down || balancing) && i>=PARK_TRANSFER-10 &&
           !controller.feedback(r,a,height,folding,down?k:PARK_END-i,steering,goal<0,*d) &&
           i>=PARK_TRANSFER-1)return "轮速与姿态时间未对齐";
        unsigned now=esp_timer_get_time();
        d->peak_can_us=std::max(d->peak_can_us,received-r.us);
        d->peak_compute_us=std::max(d->peak_compute_us,r.us-start+now-received);
        prev=r;
        d->ticks=i+1;
        d->enabled=r.enabled;
        if(i%25==0){
            d->phase=down?DRIVE_PARK:i<PARK_FINISH?DRIVE_RISE:goal<0?DRIVE_RETURN:DRIVE_BALANCE;
            d->trim_deg=height.level.trim*57.29578f;
            d->swing_deg=height.level.angle*57.29578f;
            d->diff_mm=height.level.diff*1000;
            d->weight=height.level.weight;
            d->wheel=r.ref*.01f;
            d->target=goal<0?0:goal;
            for(int j=0;j<2;j++)d->mm[j]=1000*height.extension[j];
            s->message=down?"正在折腿":i<PARK_FINISH?"正在起立":goal<0?"正在收腿":"自主平衡";
            motor_publish();
        }
        d->peak_tick_us=std::max(d->peak_tick_us,unsigned(esp_timer_get_time())-start);
        if(!period_wait())d->overruns++;
    }
}

// STOP_ALL 立即断驱。零指令会解除板上故障锁存，须在此之前保存原始故障码。
static void read_diagnostics(DriveStatus &d)
{
    for(int i=0;i<SLOT_COUNT;i++){
        auto read=[i](uint16_t key,unsigned &a,unsigned &b){
            Frame reply;
            if(can_request(uid_address(motor_uid[i]),WHEEL_QUERY,&key,2,WHEEL_DATA,&reply) && reply.len==8){
                memcpy(&a,reply.data,4);
                memcpy(&b,reply.data+4,4);
            }else a=b=UINT32_MAX;
        };
        unsigned ignored;
        auto &m=d.motor[i];
        read(9,ignored,m.fault);
        read(1,ignored,m.missed);
        read(11,m.rejected,m.timeouts);
    }
}

// 一次确认必须同时拿到新鲜的关节、轮板状态。只重发禁驱动帧，不重试运动。
static void confirm_stop(DriveStatus &d,Sample &idle)
{
    d.off=false;
    for(unsigned n=0;n<3;n++){
        if(n)vTaskDelay(20);
        can_flush();
        uint8_t k=2*n;
        JointFrame joints_off[2]={{.sequence=k,.flags=JOINT_FIELD},{.sequence=k,.flags=JOINT_FIELD}};
        ++k;
        JointFrame wheels_off[2]={{.sequence=k,.flags=WHEEL_SPEED},{.sequence=k,.flags=WHEEL_SPEED}};
        d.off_attempts=n+1;
        d.off_valid=0;
        if(!exchange(k-1,joints_off,&idle))continue;
        int enabled=idle.enabled;
        d.off_valid=idle.valid;
        if(!exchange(k,wheels_off,&idle))continue;
        d.enabled=enabled|idle.enabled;
        d.off_valid|=idle.valid;
        if(!d.enabled && d.off_valid==63){
            d.off=true;
            d.wheel=d.turn=d.demand=d.demand_yaw=d.speed=d.yaw_rate=0;
            d.coupled=false;
            return;
        }
    }
}

void drive_check_idle(DriveStatus *d)
{
    Sample idle{};
    can_send(STOP_ALL,NULL,0);
    vTaskDelay(25);
    if(!identify()){d->off=false;return;}
    if(d->phase!=DRIVE_FAULT)read_diagnostics(*d);
    confirm_stop(*d,idle);
}

void drive_run(Status *s)
{
    int changed=0;
    Sample idle={};
    can_send(STOP_ALL,NULL,0);
    vTaskDelay(25);
    const char *error=prepare(s,&idle,&changed);
    if(!error){
        period_start();
        error=s->drive.align_only ? align_park(idle) : control(s,idle);
        period_stop();
    }
    can_send(STOP_ALL,NULL,0);
    vTaskDelay(30);
    can_flush();
    auto &d=s->drive;
    d.mobile=false;
    if(changed==SLOT_COUNT-1)read_diagnostics(d);
    confirm_stop(d,idle);
    if(!error && d.off && !park_aligned(&joints,&idle))error="折腿未到位";
    for(int i=0;i<changed;i++)
        if(!wheel_slot(i+1) && !transfer_params(s,i,s->setup.saved+i) && !error)error="关节参数恢复失败";
    d.reason=error;
    if(!s->drive.off)error="六轴断驱回读失败";
    s->drive.phase=error?DRIVE_FAULT:DRIVE_IDLE;
    s->message=error?error:s->drive.align_only?"已归位断驱":"已折腿停车";
}
