#include "balance.h"
#include "fixed_gains.h"

float fixed_lqr(float length, float angle, float rate, float pitch, float pitch_rate, float previous)
{
    unsigned j=0;
    while(j+2<sizeof fixed_length/sizeof *fixed_length && length>fixed_length[j+1])j++;
    float t=(length-fixed_length[j])/(fixed_length[j+1]-fixed_length[j]);
    if(t<0)t=0;
    if(t>1)t=1;
    float state[5]={angle,rate,pitch,pitch_rate,previous};
    float u=0;
    for(int k=0;k<5;k++)
        u-=state[k]*(fixed_gain[j][k]+t*(fixed_gain[j+1][k]-fixed_gain[j][k]));
    return u;
}
