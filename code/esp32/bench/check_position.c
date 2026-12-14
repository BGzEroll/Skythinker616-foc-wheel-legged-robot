#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "position_lqi.h"
#include "settle.h"

int main(void)
{
    /* 从 MATLAB 的原始 dlqr 输出取增益，独立计算参考解。 */
    double K[6];
    for(int i=0;i<6;i++)assert(scanf("%lf",&K[i])==1);
    PositionLoop loop={.fixed_gain=true,.integral_pct=100};
    Balance b={0};
    Attitude a={0};
    double integral=0,origin=0;
    double worst=0;
    for(int tick=0;tick<SETTLE_END;tick++){
        Motion m=motion(tick);
        b.evaluations++;
        b.aligned_angle=.04f*sinf(tick*.01f);
        b.aligned_speed=.2f*cosf(tick*.01f);
        a.pitch=.01f*cosf(tick*.006f);
        a.rate=-.03f*sinf(tick*.006f);
        if(!tick)origin=b.aligned_angle+a.pitch/.325;
        float prev=.2f*sinf(.05f*tick);
        float actual=position_lqi(&loop,&b,&a,prev,m);
        double x[]={b.aligned_angle-origin-m.theta,b.aligned_speed-m.omega,
                    a.pitch-m.pitch,a.rate-m.rate,prev-m.omega,integral};
        double u=m.omega;
        for(int i=0;i<6;i++)u-=K[i]*x[i];
        integral+=.002*(x[0]+x[2]);
        worst=fmax(worst,fabs(u-actual));
        assert(fabs(m.mm-32.5*(m.theta+m.pitch/.325))<1e-4);
        if(tick%3500==6000%3500)assert(m.pitch==0 && m.rate==0 && m.omega==0);
    }
    printf("LQI peak deviation from double reference %.7g rad/s\n",worst);
    assert(worst<.0005);
}
