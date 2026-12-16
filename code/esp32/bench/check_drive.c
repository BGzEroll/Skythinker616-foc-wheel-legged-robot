/* 运行正式 drive_run。以给定编码器轨迹和 200 Hz 姿态代替实物，
 * 只核对 CAN 指令、动作切换和收尾。这里不模拟车身动力学。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "can.h"
#include "robot_config.h"

enum { LOW_PARK, ESTOP, BUS_TIMEOUT, SPEED, HIGH_PARK };
static Status state;
static int tick, seq, slot, mode, down, scenario, stages, apps, active;
static const int parked_q[]={-997,1693,1666,-923};

void vTaskDelay(int t){(void)t;}
int64_t esp_timer_get_time(void){return 100000+2000*tick;}
void period_start(void){active=1;}
bool period_wait(void){assert(tick<30000);++tick;return true;}
void period_stop(void){active=0;}
void can_flush(void){}
void motor_publish(void){stages|=1<<state.drive.phase;}
bool transfer_params(Status *s,int i,const Params *write){
    assert(!wheel_slot(i+1));
    if(apps<4)assert(write->v[P_SF]==0 && write->v[P_UMAX]==892);
    ++apps;
    s->active[i]=*write;
    return true;
}
bool matches_lqr(int s,UID u,const Params *p){
    return wheel_slot(s) && uid_equal(u,motor_uid[s-1]) && p->v[P_MECH_DIR]==1;
}
bool can_request(unsigned id,unsigned cmd,const void *data,int n,unsigned response,Frame *f){
    (void)id;(void)data;
    assert(!active && cmd==WHEEL_QUERY && n==2 && response==WHEEL_DATA);
    *f=(Frame){.len=8};
    return true;
}
bool can_identity(unsigned id,UID *uid){
    for(int i=0;i<SLOT_COUNT;i++)if(uid_address(state.setup.binding[i])==id){*uid=state.setup.binding[i];return true;}
    return false;
}
bool can_describe(unsigned id,unsigned op,unsigned s,DeviceInfo *d){
    assert(op==DISCOVER && s==0);
    for(int i=0;i<SLOT_COUNT;i++)if(uid_address(state.setup.binding[i])==id){
        *d=(DeviceInfo){.app=1,.slot=i+1,.flags=PARAM_READY,.version=MOTOR_APP_VERSION};
        return true;
    }
    return false;
}
bool can_send(unsigned id,const void *bytes,int n){
    if(id==STOP_ALL)return true;
    assert(n==8 && (id==CONTROL_A||id==CONTROL_B));
    ControlFrame c;
    memcpy(&c,bytes,n);
    if(id==CONTROL_A){mode=c.flags;slot=0;seq=c.sequence;}
    assert(seq==c.sequence && mode==c.flags);
    if(active){
        assert(mode==UQ_BALANCE);
        for(int j=0;j<2;j++)assert(abs(c.joint[j])<=892 && c.joint[j]%4==0);
        assert(abs(c.wheel)<=4000 && c.sequence==(uint8_t)tick);
    }else assert(!(mode&CONTROL_ENABLE));
    return true;
}
static float smooth(float x){
    x=fmaxf(0,fminf(x,1));
    return x*x*(3-2*x);
}
bool can_receive(Frame *f,int64_t us){
    assert(us==2000);
    if(scenario==BUS_TIMEOUT && tick==3750 && (active || seq==0))return false;
    int i=slot++,j=i-i/3;
    bool wheel=wheel_slot(i+1);
    float q;
    if(wheel)q=3500+250*sinf(.01f*tick+i);
    else{
        float k=active?1-smooth((tick-80)/1280.f):1;
        if(active && down)k=smooth((tick-down-80)/1280.f);
        float ext=active && (!down || tick<down) ? 350*smooth((tick-2800)/1500.f)*smooth((9700-tick)/1500.f):0;
        q=joints.travel[j]+(j==1||j==2?1:-1)*(parked_q[j]*k+ext);
    }
    WheelFeedback fb={
        .encoder={.angle_seq=((seq&15)<<12)|(4095&(int)lroundf(q)),.speed_centi_rad_s=40*cosf(.01f*tick+i)},
        .drive=wheel_drive(0,i*4,1,active)
    };
    if(i==3 && active && (tick==3300 || (scenario==SPEED && tick>=3700)))
        fb.encoder.speed_centi_rad_s=tick%2?270:-270;
    *f=(Frame){.id=FEEDBACK_BASE+i,.len=active||wheel==(mode==WHEEL_SPEED)?8:4};
    memcpy(f->data,&fb,f->len);
    return true;
}
void balance_read(Attitude *a){
    int sample=tick*2/5;
    float t=sample*.005f;
    *a=(Attitude){
        .samples=1000+sample,.stamp=100000+sample*5000,
        .pitch=.03f+.01f*sinf(t*9),.rate=.09f*cosf(t*9),.q={1,0,0,.002f*sinf(t)}
    };
}
bool take_motion(MotionRequest *request){(void)request;return false;}
bool drive_level(void){return true;}
int drive_target(void){
    if(!active)return 0;
    if(scenario==ESTOP && tick>=4700)return DRIVE_ESTOP;
    if(tick<2800)return 0;
    if(tick<4900)return 30;
    if(tick<7350)return 75;
    if(scenario==HIGH_PARK){down=10630;return DRIVE_STOP;}
    if(tick<10900)return 0;
    down=10900;
    return DRIVE_STOP;
}
int main(void){
    /* 高位回零需 3131 拍，首拍已开始插值，最后 150 拍卸力。 */
    const unsigned duration[]={10900+1540,4700,3750,3705,7350+3131-1+150+1540};
    for(scenario=LOW_PARK;scenario<=HIGH_PARK;scenario++){
        state=(Status){.count=6};
        tick=down=stages=apps=0;
        for(int i=0;i<SLOT_COUNT;i++){
            state.setup.binding[i]=motor_uid[i];
            state.synced[i]=true;
            state.setup.saved[i].v[P_MECH_DIR]=1;
            state.setup.saved[i].v[P_SF]=3;
            state.setup.saved[i].v[P_UMAX]=923;
            state.active[i]=state.setup.saved[i];
        }
        drive_run(&state);
        printf("drive: %s, ticks=%u, off=%d\n",state.message,state.drive.ticks,state.drive.off);
        assert(state.drive.off && !active && apps==8 && state.drive.off_valid==63);
        assert(state.drive.off_attempts==(scenario==BUS_TIMEOUT?2u:1u));
        if(scenario==BUS_TIMEOUT)assert(!strcmp(state.drive.reason,"CAN 反馈超时"));
        assert(!memcmp(state.active,state.setup.saved,sizeof state.active));
        bool fault=scenario==ESTOP || scenario==BUS_TIMEOUT || scenario==SPEED;
        assert(state.drive.peak_speed==270 && state.drive.peak_slot==4);
        assert((state.drive.peak_mean>1250)==(scenario==SPEED));
        assert(state.drive.phase==(fault?DRIVE_FAULT:DRIVE_IDLE));
        int expected=(1<<DRIVE_RISE)|(1<<DRIVE_BALANCE);
        if(!fault)expected|=1<<DRIVE_PARK;
        if(scenario==HIGH_PARK)expected|=1<<DRIVE_RETURN;
        assert(stages==expected && state.drive.ticks==duration[scenario]);
    }
}
