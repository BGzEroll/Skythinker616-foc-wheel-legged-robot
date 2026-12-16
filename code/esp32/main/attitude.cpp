#include <math.h>
#include "balance.h"

#ifndef ATTITUDE_KP
#define ATTITUDE_KP 4.f
#endif

static void normalize(float *q)
{
    float s=1/sqrtf(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
    for(int i=0;i<4;i++)q[i]*=s;
}

void attitude_update(Attitude *a,const float accel[3],const float gyro[3],float dt)
{
    float ax=accel[0],ay=accel[1],az=accel[2];
    float g=sqrtf(ax*ax+ay*ay+az*az);
    a->accel_norm=g;
    float *q=a->q;
    if(++a->samples<=IMU_ZERO){
        /* 静止上电，初始航向为零。 */
        for(int i=0;i<3;i++)a->bias[i]+=(gyro[i]-a->bias[i])/a->samples;
        float pitch=atan2f(-ax,hypotf(ay,az)),roll=atan2f(ay,az);
        a->pitch+=(pitch-a->pitch)/a->samples;
        a->roll+=(roll-a->roll)/a->samples;
        float cp=cosf(a->pitch/2),sp=sinf(a->pitch/2);
        float cr=cosf(a->roll/2),sr=sinf(a->roll/2);
        q[0]=cr*cp;q[1]=sr*cp;q[2]=cr*sp;q[3]=-sr*sp;
        return;
    }

    float w=q[0],x=q[1],y=q[2],z=q[3];
    float wx=gyro[0]-a->bias[0],wy=gyro[1]-a->bias[1],wz=gyro[2]-a->bias[2];
    a->rate=wy*cosf(a->roll)-wz*sinf(a->roll);
    a->roll_rate=wx+tanf(a->pitch)*(wy*sinf(a->roll)+wz*cosf(a->roll));
    a->yaw_rate=(wy*sinf(a->roll)+wz*cosf(a->roll))/cosf(a->pitch);
    /* Mahony 比例校正，重力方向约束横滚和俯仰，六轴没有绝对航向。 */
    if(fabsf(g-1)<.12f){
        float vx=2*(x*z-w*y),vy=2*(w*x+y*z),vz=1-2*(x*x+y*y);
        float k=ATTITUDE_KP/g;
        wx+=k*(ay*vz-az*vy);
        wy+=k*(az*vx-ax*vz);
        wz+=k*(ax*vy-ay*vx);
    }
    q[0]=w-.5f*dt*(x*wx+y*wy+z*wz);
    q[1]=x+.5f*dt*(w*wx+y*wz-z*wy);
    q[2]=y+.5f*dt*(w*wy+z*wx-x*wz);
    q[3]=z+.5f*dt*(w*wz+x*wy-y*wx);
    normalize(q);
    w=q[0];x=q[1];y=q[2];z=q[3];
    float up_y=2*(w*x+y*z),up_z=1-2*(x*x+y*y);
    a->pitch=atan2f(2*(w*y-x*z),hypotf(up_y,up_z));
    a->roll=atan2f(up_y,up_z);
}
