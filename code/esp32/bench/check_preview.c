#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "balance.h"

int main(void)
{
    Attitude imu={.samples=IMU_ZERO+1};
    Balance b={0};
    WheelHistory h={0};
    int signs[]={1,-1};
    /* 2 ms 一拍，轮角跨过 4095，计时器同时回绕。 */
    for(int k=0;k<15;k++){
        uint32_t stamp=UINT32_MAX-13000u+2000u*k;
        int angle[]={0,0,(4090+k)&4095,0,0,(6-k)&4095};
        int speed[]={0,0,10*k,0,0,-10*k};
        imu.stamp=stamp+1000;
        balance_step(&b,&h,stamp,&imu,angle,speed,signs,k*.01f);
        if(k<4)assert(!b.evaluations);
        else{
            float expected=fixed_lqr(.084f,(k-3.5f)*6.2831853f/4096,(k-3.5f+4384.f/2000)*.1f,0,0,k*.01f);
            assert(fabsf(b.reference-expected)<1e-5f);
        }
    }
    assert(b.evaluations==11);
    puts("PASS: wheel directions, wrap and IMU alignment");
}
