/* MATLAB fixed_leg_lqr 输出的每行依次为腿长和五个反馈系数。 */
#include <math.h>
#include <stdio.h>
#include "balance.h"

int main(void)
{
    float length, worst=0;
    int n=0;
    while(scanf("%f",&length)==1){
        for(int i=0;i<5;i++){
            float gain;
            if(scanf(",%f",&gain)!=1)return 1;
            float u=fixed_lqr(length,i==0,i==1,i==2,i==3,i==4);
            float error=fabsf(u+gain);
            if(!isfinite(error))return 1;
            if(error>worst)worst=error;
        }
        n++;
    }
    printf("%d lengths, max absolute error %.8g\n",n,worst);
    return n!=11 || worst>2e-5f;
}
