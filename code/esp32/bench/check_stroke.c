/* 主机校验。由理想对中姿态反算编码器，检查 500 Hz 轨迹和增益切换。
 * 不模拟电机和负载。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#define STAND_VMC_LQI 1
#define STAND_MANUAL_REAR 1
#include "position_lqi.h"
#include "can_protocol.h"
enum { SETTLE=150 };
typedef struct { uint16_t phase[4],travel[4]; uint8_t amplitude[4]; } Plan;
typedef struct { uint16_t angle[6]; int pitch; } Sample;
static int offset(unsigned a,unsigned b){return (int)((a-b+2048)&4095)-2048;}
#include "vmc_probe.h"
#include "stroke.h"
#include "height.h"

/* 保持、途中改目标和回零。复用台架反解输入，检查正式固件的分段调度。 */
static void check_height(const Plan *p)
{
    Height h={0};
    PositionLoop loop={0};
    Sample sample={0};
    for(int j=0;j<4;j++)sample.angle[j+j/2]=p->travel[j];
    JointFrame cmd[2]={0};
    for(int k=0;k<13000;k++){
        int target=k<600?25:k<5500?75:k<8700?37:0;
        memset(cmd,0,sizeof cmd);
        assert(height_step(&h,target,p,&sample,cmd,&loop));
        if(k==600)assert(h.to==25);
        if(k==5400 || k==8600){
            assert(h.tick==h.ramp && h.to==target);
            for(int j=0;j<2;j++)assert(fabsf(1000*h.extension[j]-target)<.06f);
        }
        if(k>=11000)assert(!h.age && !loop.extension);
        float t=h.ramp?(float)h.tick/h.ramp:0;
        float x=h.from+(h.to-h.from)*t*t*t*(10+t*(6*t-15));
        double d=.061+.001*x,r=hypot(.03,d);
        double q=atan2(d,-.03)-acos((r*r+.05*.05-.105*.105)/(.1*r));
        int delta=lround((q+.154685)*4096/(2*M_PI));
        for(int j=0;j<4;j++){
            int amp=cmd[j/2].amplitude[j%2];
            assert(amp<=p->amplitude[j] && (h.age || !amp));
            sample.angle[j+j/2]=(p->travel[j]+(j==1||j==2?delta:-delta))&4095;
        }
    }
}

int main(void)
{
    const Plan p={.travel={855,3454,509,3690},.amplitude={196,196,196,196}};
    check_height(&p);
    PositionLoop filter={0};
    Attitude level={0};
    Balance balance={.evaluations=1999,.aligned_speed=1};
    float raw=position_lqi(&filter,&balance,&level,0,(Motion){0});
    assert(fabsf(raw-2.782816f)<1e-5f);
    balance.evaluations++;
    assert(fabsf(position_lqi(&filter,&balance,&level,0,(Motion){0})-.2f*raw)<1e-5f);
    balance.aligned_angle=1;
    position_lqi(&filter,&balance,&level,0,(Motion){0});
    assert(fabsf(filter.integral-.002f)<1e-7f);
    filter.extension=.028f;
    filter.blend=1;
    position_lqi(&filter,&balance,&level,0,(Motion){0});
    assert(fabsf(filter.integral-.004f)<1e-7f);
    int max_delta=0;
    float peak=0;
    for(int mm=2;mm<=75;mm++){
        Stroke stroke={0};
        StrokePlan plan={.mm=mm,.ramp=281+30*mm,.hold=500,.amplitude=196,
            .kp=130,.kd=105,.swing=145,.damping=100,.support=120,.ki=200};
        plan.crc=can_crc32(&plan,sizeof plan-4);
        assert(stroke_rx(&stroke,'V',2500,0));
        for(int k=0;k<sizeof plan;k++)assert(stroke_rx(&stroke,((uint8_t *)&plan)[k],2500,0));
        assert(stroke.plan.mm==mm && stroke.start==2500);
        JointFrame frame[2]={0};
        int ramp=plan.ramp, duration=2*(SETTLE+ramp+250)+500;
        PositionLoop loop={0};
        Balance b={.evaluations=4000,.aligned_angle=-.04f};
        Attitude a={.pitch=.04f};
        /* 初始指令取低位固定点，隔离轨迹切换本身引入的变化。 */
        float u=.04f*(73.606805f-5.548154f)/1.044789f;
        for(int i=0;i<duration;i++){
            int t=i<duration/2?i:duration-1-i;
            float x=fmaxf(0,fminf(1,(t-SETTLE)/(float)ramp));
            float step=.001f*mm*x*x*x*(10+x*(6*x-15));

            double d=.061+step,r=hypot(.03,d);
            double q=atan2(d,-.03)-acos((r*r+.05*.05-.105*.105)/(.1*r));
            int delta=lround((q+.154685)*4096/(2*M_PI));
            if(delta>max_delta)max_delta=delta;
            assert(delta>=0 && delta<=870);
            Sample sample={0};
            for(int j=0;j<4;j++)
                sample.angle[j+j/2]=(p.travel[j]+(j==1||j==2?delta:-delta))&4095;
            assert(stroke_step(&stroke,2500+i,&p,&sample,frame,&loop,&(Sample){0}));
            for(int j=0;j<2;j++){
                LegState *leg=stroke.legs+j;
                peak=fmaxf(peak,fabsf(leg->length-leg->length0-step));
                for(int k=0;k<2;k++){
                    assert(frame[j].amplitude[k]<=plan.amplitude);
                    if(t<=60)assert(!frame[j].amplitude[k]);
                }
            }
            float v=position_lqi(&loop,&b,&a,u,(Motion){0});
            assert(fabsf(v-u)<.0002f);
            u=v;
        }
        assert(stroke_step(&stroke,2500+duration,&p,NULL,frame,&loop,NULL));
        assert(!stroke.duration && !loop.extension);
    }
    printf("2..75 mm, peak FK quantization %.4f mm, max encoder travel %d counts\n",peak*1000,max_delta);
    assert(peak<.00006f);
}
