#include "rover.h"
#include <cassert>
#include <cstdio>

bool take_motion(MotionRequest *){return false;}

int main()
{
    rover::Reference r;
    // 指令恰在本拍 CAN 交换期间到达，之后微秒计数器回绕。
    uint32_t now=0xfffe0000;
    MotionRequest velocity{MOTION_VELOCITY,.06f,-.4f,now+800};
    r.advance(&velocity,now,false);
    assert(r.speed>0 && r.rate<0);
    for(int i=1;i<=175;i++)r.advance(nullptr,now+=2000,false);
    assert(r.speed==velocity.linear && r.rate==velocity.angular);
    for(int i=0;i<160;i++)r.advance(nullptr,now+=2000,false);
    assert(r.stopped());
    float start=r.position,heading=r.yaw;
    MotionRequest move{MOTION_DISTANCE,-.05f,.32f,now};
    for(int i=0;i<800;i++)r.advance(i?nullptr:&move,now+=2000,false);
    assert(r.stopped() && fabsf(r.position-start+.05f)<1e-6f && fabsf(r.yaw-heading-.32f)<1e-6f);
    for(int i=0;i<50;i++)r.advance(i?nullptr:&move,now+=2000,false);
    for(int i=0;i<60;i++)r.advance(nullptr,now+=2000,true);
    assert(r.stopped());

    // 正反向切换、续发与松开。轨迹整形不应产生永久里程偏移。
    rover::Reference run;
    float area=0;
    for(int i=0;i<2600;i++){
        MotionRequest cmd{MOTION_VELOCITY,i<950?.14f:-.14f,0,now};
        run.advance(i<1700 ? &cmd:nullptr,now,false);
        now+=2000;
        area+=rover::dt*run.velocity;
        assert(fabsf(run.path-area)<.00001f && fabsf(run.feedforward)<3);
        if(i==60)assert(run.feedforward<0);
        if(i==1040)assert(run.feedforward>0);
    }
    assert(fabsf(run.path-run.position)<.00001f && fabsf(run.feedforward)<.001f);
    rover::Controller c;
    Height h{};
    DriveStatus d{};
    Attitude a{.samples=100,.q={1}};
    Sample r0{};
    for(int j=0;j<4;j++)r0.angle[j+j/2]=joints.travel[j];
    for(int i=0;i<2100;i++){
        r0.us=now+=2000;
        a.stamp=now;
        c.feedback(r0,a,h,false,0,false,false,d);
    }
    assert(d.mobile && !d.coupled);
    a.pitch=.47f;
    a.rate=3;
    a.yaw_rate=2;
    assert(c.feedback(r0,a,h,false,0,false,false,d));
    c.output(r0,false,d);
    assert(r0.ref==4000 && !r0.differential && d.saturated==1);
    puts("PASS: motion lease, wrap, relative move, park and balance priority");
}
