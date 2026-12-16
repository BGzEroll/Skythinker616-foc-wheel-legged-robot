#include <cmath>
#include <iterator>
#include <algorithm>
#include "rover.h"

namespace rover {
using std::clamp;

bool Estimate::update(const Attitude &a,const Sample &r,const Height &h,bool rolling,bool yawCommand)
{
    int angles[6]={0,0,r.angle[2],0,0,r.angle[5]};
    int speeds[6]={0,0,r.wheel[0],0,0,r.wheel[1]};
    const int signs[]={1,1};
    // 两帧控制帧发送后才锁定编码器快照。用 B 帧结束时刻近似两轮的共同时间。
    if(!balance_align(&aligned,&history,r.us+250,&a,angles,speeds,signs))return false;
    auto &s=state;
    s.angle=aligned.aligned_angle;
    s.speed=aligned.aligned_speed;
    s.pitch=a.pitch; s.rate=a.rate;
    s.roll=a.roll; s.rollRate=a.roll_rate; s.yawRate=a.yaw_rate;
    if(!rolling)return true;
    float rod[2], u[2];
    for(int side=0;side<2;side++){
        const auto &l=h.legs[side];
        LegGeometry low;
        if(!h.age){
            int j=2*side,k=3*side,dir=side?1:-1;
            float front=-.154685f+dir*offset(r.angle[k],joints.travel[j])*radians;
            float rear=3.296278f+dir*offset(r.angle[k+1],joints.travel[j+1])*radians;
            if(!vmc_geometry(front,rear,&low))return false;
        }
        const auto &g=h.age?l.geometry:low;
        u[side]=g.u;
        if(!running)rod0[side]=g.rod;
        rod[side]=g.rod-rod0[side];
        s.length[side]=h.extension[side];
        s.swing[side]=l.angle-l.angle0;
        s.dl[side]=l.rate_length;
        s.da[side]=l.rate_angle;
    }
    const float *q=a.q;
    float gyro=atan2f(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]));
    float enc=(radius*((history.wheel_sum[1]-history.wheel_sum[0])*radians+rod[1]-rod[0])
               -(u[1]-u[0]))/track;
    float mean=.5f*(rod[0]+rod[1]);
    rodRate+=.1f*((mean-s.rod)/dt-rodRate);
    s.rod=mean;
    float path=radius*(s.angle+a.pitch+mean);
    // 起立回摆的位移不属于用户行驶参考。进入可操控状态时对齐里程零点。
    if(samples()<=2000)origin=path;
    if(!running){
        lastGyro=gyro; lastEncoder=enc;
        running=true;
    }
    float turn=remainderf(gyro-lastGyro,6.28318531f);
    lastGyro=gyro;
    float wheelTurn=clamp(enc-lastEncoder,-.02f,.02f);
    lastEncoder=enc;
    s.yawRate-=bias;
    s.yaw+=turn-dt*bias;
    // 转动期间轮差易受接触滑移和腿部运动影响。制动结束再从当前方向累计轮差。
    if(yawCommand || fabsf(s.yawRate)>.14f)turning=125;
    if(turning){
        --turning;
        heading=s.yaw;
        calm=0;
    }else{
        heading+=wheelTurn;
        s.yaw+=.002f*symmetric(heading-s.yaw,.18f);
        // 静止保持时每秒估一次剩余零偏，避开起步、转向与升降。
        if(fabsf(s.speed)>.8f || fabsf(h.velocity)>.002f)calm=0;
        if(!calm)gyroSum=wheelSum=0;
        gyroSum+=turn;
        wheelSum+=wheelTurn;
        if(++calm==500){
            if(fabsf(wheelSum)<.01f && fabsf(gyroSum)<.025f)
                bias+=.5f*(gyroSum-wheelSum-bias);
            calm=0;
        }
    }
    s.distance=path-origin;
    s.velocity=radius*(s.speed+a.rate+rodRate);
    return true;
}

void Reference::advance(const MotionRequest *input,uint32_t now,bool park)
{
    if(input){
        // 在回中制动期间保持同一套规划参数，不在加速途中切换时间常数。
        if(stopped() && fabsf(velocity)<.0001f && input->mode!=MOTION_HOLD)
            joystick=input->mode==MOTION_VELOCITY;
        command=*input;
        end=position+command.linear;
        endYaw=yaw+command.angular;
    }
    if(park || (command.mode==MOTION_VELOCITY && int32_t(now-command.stamp)>350000))
        command.mode=MOTION_HOLD;
    auto axis=[&](float &x,float &v,float target,float goal,float vmax,float accel){
        float desired=0;
        if(command.mode==MOTION_VELOCITY)desired=goal;
        if(command.mode==MOTION_DISTANCE){
            float delta=target-x;
            desired=copysignf(fminf(sqrtf(2*accel*fabsf(delta)),vmax),delta);
            if(fabsf(delta)<2*dt*dt*accel && fabsf(v)<3*dt*accel){x=target;v=0;return;}
        }
        v+=symmetric(desired-v,accel*dt);
        x+=v*dt;
    };
    // 只约束运动参考的导数，不处理 LQI 的输出。
    axis(position,speed,end,command.linear,.11f,joystick?.56f:.32f);
    axis(yaw,rate,endYaw,command.angular,.90f,joystick?4.8f:2.2f);

    // 倒立摆平坦输出 z = 轮角 + 俯仰 / b。只平滑用户参考，反馈和限幅仍逐拍直通。
    // 两级一阶环节的速度差给出解析导数，避免对测量值差分。
    float tau=joystick?.060f:.080f;
    float slope=(speed-first)/tau;
    first+=dt*slope;
    float jerk=(slope-acceleration)/tau;
    acceleration+=dt*jerk;
    velocity+=(dt/tau)*(first-velocity);
    // 从未滤波里程精确扣除两个离散环节的滞后量，避免停住后累积偏差。
    path=position-(tau-dt)*(first+velocity);
    // 按 25 mm 联合增益折算为共模轮速，留出模型误差余量。推导见 rover_motion.m。
    // 摇杆换向时先把一部分倾身分给共摆，减小轮速对加速度阶跃的反冲。
    swing=joystick ? -.078f*slope : 0;
    // 水平加速会被重力校正部分解释为反向俯仰。按姿态融合 Kp=1/s 估算这项偏差，
    // 只补规划运动的部分，不对轮速差分，也不改姿态遥测和停机判据。
    float planned=joystick?velocity:0;
    cruise+=dt*(planned-cruise);
    tiltError=.80f*(planned-cruise)/9.81f;
    feedforward=joystick ? -5.9f*acceleration-.26f*jerk : -5.7f*acceleration-.45f*jerk;
}

void Controller::output(Sample &r,bool steering,DriveStatus &status)
{
    r.ref=lroundf(symmetric(common,40)*100);
    int room=4000-abs(r.ref);
    int turn=steering?r.differential:lroundf(100*difference);
    r.differential=clamp(turn,-room,room);
    saturated=abs(r.ref)>=4000;
    if(saturated || turn!=r.differential)++status.saturated;
}

// 每个节点的双输入设计与六输入设计共享前十个状态。
static void solve(float mm,unsigned samples,const float *x,bool joint,float *result,float *schedule)
{
    int lo=0;
    float w=smooth((int(samples)-500)/1500.f);
    if(samples>=2000){
        float node=clamp(mm*.04f,0.f,3.f);
        lo=1+std::min(2,int(node));
        w=node-(lo-1);
    }
    auto apply=[&](const auto &gains){
        const auto &a=gains[lo],&b=gains[lo+1];
        for(unsigned i=0;i<std::size(a);++i){
            float sum=0;
            for(unsigned j=0;j<std::size(a[i]);++j){
                float gain=a[i][j]+w*(b[i][j]-a[i][j]);
                sum+=gain*x[j];
            }
            result[i]=sum;
        }
        int i=0;
        for(int j:{0,2,8,3})schedule[i++]=a[0][j]+w*(b[0][j]-a[0][j]);
    };
    if(joint)apply(coupled);
    else apply(dual);
}

bool Controller::feedback(const Sample &r,const Attitude &a,const Height &h,
                          bool folding,int elapsed,bool steering,bool park,DriveStatus &d)
{
    if(!sensors.update(a,r,h,!steering,fabsf(reference.rate)>.01f))return false;
    const auto &s=sensors.state;
    unsigned n=sensors.samples();
    if(n==1)origin=s.angle+s.pitch/.325f;
    MotionRequest next{};
    bool mobile=!steering && !park && n>=2000;
    bool received=mobile && take_motion(&next);
    reference.advance(received?&next:nullptr,r.us,park);
    float v=reference.velocity/radius, turn=reference.rate*(track/(2*radius));
    const auto &level=h.level;
    float w=level.weight;
    float ext=.5f*(s.length[0]+s.length[1]);
    // 工作点随腿长变化。模型已显式反馈共摆，轮角只补入其余定子转角。
    float swing=w*level.angle;
    float theta=s.angle-origin-reference.path/radius;
    float stator=steering?0:s.rod;
    float x[24]={
        theta+stator+.98f*swing,s.speed-v,s.pitch,s.rate,
        steering?0:s.yaw-reference.yaw,steering?0:s.yawRate-reference.rate,
        r.ref*.01f-v,steering?0:r.differential*.01f-turn,integral,yawIntegral,
        swing,w*level.speed,w*.5f*(s.swing[1]-s.swing[0]),w*.5f*(s.da[1]-s.da[0]),
        ext-h.step,.5f*(s.dl[0]+s.dl[1])-h.velocity,
        (s.length[1]-s.length[0])/track,(s.dl[1]-s.dl[0])/track,
        s.roll,s.rollRate,level.pitch_i,level.roll_i,level.trim,level.diff*2/track
    };
    float u[6]={},k[4];
    bool joint=h.age>0;
    solve(ext*1000,n,x,joint,u,k);
    // 变高度时使积分输出连续，避免把增益变化当作新的位置误差。
    if(gainI && (gainI!=k[2] || gainPitch!=k[1])){
        float change=(gainPosition-k[0])*x[0]+(gainPitch-k[1])*(s.pitch-x[10]);
        float value=symmetric((gainI*integral+change)/k[2],4.f);
        u[0]+=k[2]*(value-integral);
        integral=value;
    }
    gainPosition=k[0];gainPitch=k[1];gainI=k[2];
    // 预摆会带动车体俯仰。以当前可实现的共摆速率提前扣除这部分运动，
    // 当观测器追上关节时消退，避免把腿部主动运动当成额外的平衡误差。
    float rateGain=k[3];
    float coupling=.87f*w*level.assist*rateGain*(.90f*level.trimRate-.65f*level.trimSlow);
    float feed=reference.feedforward-coupling+k[1]*reference.tiltError;
    common=u[0]+v+feed;
    difference=symmetric(u[1]+turn,5.f);
    if(folding){
        float mix=smooth((elapsed-220)/410.f);
        float rise=1.16f*s.speed+26*s.pitch+4.6f*s.rate;
        common+=mix*(rise-common);
    }
    if(!saturated)integral=symmetric(integral+dt*(theta+s.pitch+stator),4.f);
    if(!steering && fabsf(difference)<5 && abs(r.ref)+abs(r.differential)<4000)
        yawIntegral=symmetric(yawIntegral+dt*x[4],.5f);
    legs={u[2],u[3],u[4],u[5],reference.swing};
    if(d.ticks%5==0){
        // 100 Hz 同拍快照。环形缓存只由 CAN 任务写，HTTP 从发布副本读取。
        auto mm=[](float v){return int16_t(lroundf(v*1000));};
        auto deg=[](float v){return int16_t(lroundf(v*5729.578f));};
        d.history[(d.ticks/5)%MOTION_SAMPLES]={
            d.ticks+1,mm(reference.inputSpeed()),deg(reference.inputTurn()),
            mm(reference.speed),mm(reference.velocity),mm(s.velocity),
            deg(reference.rate),deg(s.yawRate),deg(s.pitch),deg(s.roll),
            deg(level.angle),deg(level.trim),int16_t(lroundf(ext*10000)),
            int16_t(lroundf(feed*100)),deg(s.rate)};
    }
    d.distance=s.distance;d.speed=s.velocity;
    d.yaw=s.yaw;d.yaw_rate=s.yawRate;d.turn=r.differential*.01f;
    d.target_m=reference.position;d.target_yaw=reference.yaw;
    d.demand=reference.speed;d.demand_yaw=reference.rate;
    d.mobile=mobile;d.coupled=joint;d.command_age=reference.age(r.us);
    for(int i=0;i<2;i++){
        d.leg_rate[i]=s.dl[i]; d.leg_swing[i]=s.swing[i]; d.leg_swing_rate[i]=s.da[i];
    }
    return true;
}
}
