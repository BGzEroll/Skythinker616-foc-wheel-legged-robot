#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "balance.h"

int main(void)
{
    Attitude a={0};
    float g[]={0,0,1},bias[]={.02f,-.04f,.01f};
    for(int i=0;i<IMU_ZERO;i++)attitude_update(&a,g,bias,.005f);
    assert(a.q[0]==1);
    float turn[]={.02f,.46f,.01f};
    for(int i=0;i<IMU_HZ;i++){
        float p=.5f*i/IMU_HZ;
        float gravity[]={-sinf(p),0,cosf(p)};
        attitude_update(&a,gravity,turn,.005f);
    }
    assert(fabsf(a.pitch-.5f)<1e-5f && fabsf(a.rate-.5f)<1e-5f);
    for(int i=0;i<600;i++)attitude_update(&a,g,bias,.005f);
    assert(fabsf(a.pitch)<1e-5f);
    float yaw[]={.02f,-.04f,1.01f};
    for(int i=0;i<IMU_HZ;i++)attitude_update(&a,g,yaw,.005f);
    assert(fabsf(a.q[3]-sinf(.5f))<1e-5f);
    float norm=0;
    for(int j=0;j<4;j++)norm+=a.q[j]*a.q[j];
    assert(fabsf(norm-1)<1e-6f);
    puts("PASS: bias, pitch rate, tilt recovery, yaw and quaternion norm");
}
