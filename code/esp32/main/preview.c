#include "balance.h"

/* 在相邻两次实际 CAN 发包时刻之间插值，所有时差均小于 16 ms。 */
static bool interpolate(const WheelHistory *h,const float *values,uint32_t target,float *out)
{
    unsigned j=(h->count-1)%8;
    if((int32_t)(target-h->us[j])>0)return false;
    for(unsigned k=1;k<8 && k<h->count;k++){
        unsigned i=(j+7)%8;
        int32_t offset=target-h->us[i];
        if(offset>=0){
            float fraction=(float)offset/(h->us[j]-h->us[i]);
            *out=values[i]+fraction*(values[j]-values[i]);
            return true;
        }
        j=i;
    }
    return false;
}

void balance_step(Balance *b,WheelHistory *h,uint32_t wheel_us,const Attitude *a,
                     const int *angles,const int *speeds,const int *signs,float previous)
{
    float angle=0,speed=0;
    for(int j=0;j<2;j++){
        int i=2+3*j;
        if(h->count)h->wheel_sum[j]+=((angles[i]-h->wheel_prev[j]+2048)&4095)-2048;
        h->wheel_prev[j]=angles[i];
        angle+=signs[j]*h->wheel_sum[j]*(3.14159265f/4096);
        speed+=signs[j]*speeds[i]*.005f;
    }
    unsigned i=h->count++%8;
    h->us[i]=wheel_us;
    h->angle[i]=angle;
    h->speed[i]=speed;
    /* IMU 滤波与读取合计暂估 8 ms。轮板 PLL 速度相对原始角度滞后约 4 ms。 */
    if(a->samples<=IMU_ZERO || !interpolate(h,h->angle,a->stamp-8000,&angle)
       || !interpolate(h,h->speed,a->stamp-4000,&speed))return;
    b->reference=fixed_lqr(.084f,angle,speed,a->pitch,a->rate,previous);
    b->evaluations++;
}
