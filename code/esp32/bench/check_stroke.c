/* 主机校验。由理想对中姿态反算编码器，检查 500 Hz 轨迹和增益切换。
 * 不模拟电机和负载。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "height.h"
enum { SETTLE=LEG_SETTLE };
#include "stroke.h"

/* 保持、途中改目标和回零。复用台架反解输入，检查正式固件的分段调度。 */
static void check_height(const JointCalibration *p)
{
    Height h={0};
    PositionLoop loop=balance_loop;
    Sample sample={0};
    for(int j=0;j<4;j++)sample.angle[j+j/2]=p->travel[j];
    ControlFrame cmd[2]={0};
    for(int k=0;k<13000;k++){
        int target=k<600?25:k<5500?75:k<8700?37:0;
        memset(cmd,0,sizeof cmd);
        assert(height_step(&h,target,p,&sample,cmd,&loop,&(Attitude){0},false,&(LegTargets){0}));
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
            int amp=abs(cmd[j/2].joint[j%2]);
            assert(amp<=4*p->amplitude[j] && amp%4==0 && (h.age || !amp));
            sample.angle[j+j/2]=(p->travel[j]+(j==1||j==2?delta:-delta))&4095;
        }
    }
}

/* 单位力矩映射的转置应与正解差分给出的径向和切向速度一致。 */
static void check_velocity(void)
{
    for(int mm=0;mm<=75;mm++){
        double d=.061+.001*mm,r=hypot(.03,d);
        float q=atan2(d,-.03)-acos((r*r+.05*.05-.105*.105)/(.1*r));
        float u,y,du,dy,radial[2],tangent[2];
        assert(vmc_position(q,M_PI-q,&u,&y));
        assert(vmc_torque(u,y,0,1,radial) && vmc_torque(u,y,d,0,tangent));
        for(int k=0;k<2;k++){
            assert(vmc_position(q+(k?0:.001),M_PI-q+(k?.001:0),&du,&dy));
            assert(fabsf(1000*(dy-y)-radial[k])<.0002f);
            assert(fabsf(1000*(du-u)-tangent[k])<.0002f);
        }
    }
}

static void check_level(void)
{
    for(int sign=-1;sign<=1;sign+=2){
        Level l={0};
        Attitude a={.pitch=.04f*sign,.roll=.02f*sign};
        for(int k=0;k<1000;k++)level_step(&l,&a,true,.025f,0,&(LegTargets){.swing=-sign*.16f,.roll=sign*.09f});
        assert(l.weight==1 && l.trim*sign<-.1f && l.diff*sign>.005f);
        LegState legs[2]={{.angle=.08f},{.angle=-.02f}};
        PositionLoop pos=balance_loop;
        for(int k=0;k<400;k++)level_feedback(&l,legs,&pos);
        assert(fabsf(pos.swing-.98f*.03f)<1e-6f && fabsf(pos.swing_rate)<1e-5f);
        for(int k=0;k<1600;k++)level_step(&l,&a,true,.037f,0,&(LegTargets){.swing=-sign*.3f});
        assert(fabsf(l.trim+.24f*sign)<.00001f);
        for(int k=0;k<1000;k++)level_step(&l,&a,false,.025f,0,&(LegTargets){0});
        assert(!l.weight && fabsf(l.trim)<1e-6f && fabsf(l.diff)<1e-6f);
        for(int k=0;k<1000;k++)level_step(&l,&a,true,.075f,1,&(LegTargets){0});
        assert(!l.weight && !l.pitch_i && !l.roll_i);
    }
}

int main(void)
{
    check_velocity();
    check_level();
    const JointCalibration p=joints;
    check_height(&p);
    PositionLoop filter=balance_loop;
    Attitude level={0};
    Balance balance={.evaluations=1999,.aligned_speed=1};
    float raw=position_lqi(&filter,&balance,&level,0,(Motion){0});
    assert(fabsf(raw-2.782816f)<1e-5f);
    balance.evaluations++;
    assert(fabsf(position_lqi(&filter,&balance,&level,0,(Motion){0})-raw)<1e-5f);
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
        for(size_t k=0;k<sizeof plan;k++)assert(stroke_rx(&stroke,((uint8_t *)&plan)[k],2500,0));
        assert(stroke.plan.mm==mm && stroke.start==2500);
        ControlFrame frame[2]={0};
        int ramp=plan.ramp, duration=2*(SETTLE+ramp+250)+500;
        PositionLoop loop=balance_loop;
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
                    assert(abs(frame[j].joint[k])<=4*plan.amplitude);
                    if(t<=60)assert(!frame[j].joint[k]);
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
