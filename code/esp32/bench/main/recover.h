#include "stroke.h"
#include "park.h"

static bool park_wait(const Plan *p,Sample *current)
{
    unsigned last=esp_timer_get_time();
    while((unsigned)(esp_timer_get_time()-last)<=250000){
        uint8_t ch;
        while(!esp_rom_output_rx_one_char(&ch)){
            if(ch=='G'){
                JointFrame zero[2]={{.flags=JOINT_FIELD},{.flags=JOINT_FIELD}};
                can_flush();
                return exchange(0,zero,current,false) && current->valid==15 && !current->enabled &&
                       park_aligned(&p->joints,current);
            }
            if(ch!='K')return false;
            last=esp_timer_get_time();
        }
        vTaskDelay(5);
    }
    return false;
}


/* 两次独立的 RAM 试验。第一段从膝盖着地搭到箱沿，第二段从箱沿回正并持续平衡。
 * 位移按 S1、S2、S4、S5 的 AS5600 计数，正方向为伸腿。 */
static bool recover_cycle(const Plan *p,Sample *current)
{
    Sample idle=*current;
    if(p->speed_limit!=4000||p->hold!=1800||(p->move<1 || p->move>9))return false;
    /* 8 为对角起停，9 从已落地姿态回到对角停车位。1/2 为 S6 搭箱和回正，3 直接平衡，4/5 从后膝、6/7 从前膝用 S3 搭箱和回正。 */
    const bool park_only=p->move==9;
    const bool diagonal=p->move>=8;
    const bool mirror=p->move>=4 && !diagonal;
    const bool nose=p->move>=6 && !diagonal;
    const bool lift=p->move==1 || p->move==4 || p->move==6;
    const bool direct=p->move==3 || park_only;
    const int *start=nose ? (int[]){251,-119,-635,1769} :
                     mirror ? (int[]){298,-148,-704,1720} : (int[]){-911,1728,-3,-3};
    const int rear_joint=mirror?3:1;
    const int wheel=mirror?2:5;
    int wheel_zero=idle.angle[wheel];
    int origin[4];
    for(int j=0;j<4;j++){
        origin[j]=extension(&p->joints,&idle,j);
        int expected=diagonal && !park_only?parked[j]:(lift||direct)?0:start[j^nose];
        if(park_only ? (parked[j]>0 ? origin[j]<-100 || origin[j]>1850 : origin[j]<-1100 || origin[j]>160) :
           abs(origin[j]-expected)>((lift||direct)?36:90)){puts("POSE");return false;}
    }
    enum { CAP=800 };
    Sample *log=calloc(CAP,sizeof(Sample));
    if(!log)return false;
    JointFrame cmd[2]={{.flags=JOINT_FIELD},{.flags=JOINT_FIELD}};
    unsigned last=esp_timer_get_time();
    TickType_t tick=xTaskGetTickCount();
    int n=0,reason=0;
    PositionLoop position=balance_loop;
    WheelHistory history={0};
    Balance feedback={0};
    const int transfer=park_only ? INT32_MAX : diagonal ? PARK_TRANSFER : lift ? INT32_MAX : direct ? 10 : mirror ? 3350 : 2110;
    const int unload=diagonal ? PARK_FINISH : lift ? (mirror?3690:3040) : transfer+(mirror?380:280);
    Stroke stroke={0};
    int last_ref=0,park_tick=park_only?0:-1;
    bool requested=false,standby=false;
    int yaw_origin=0;
    float heading=0;
    float power[4]={0};
    float integral[4]={0};
    for(int i=0;;i++){
        uint8_t ch;
        while(!esp_rom_output_rx_one_char(&ch)){
            if(!lift && !park_only && stroke_rx(&stroke,ch,i,transfer))continue;
            if(diagonal && (ch=='P' || ch=='H')){
                requested=true;
                standby=ch=='H';
                continue;
            }
            if(i>=transfer && ch>='0' && ch<='4'){
                position.filter_ms=2*(ch-'0');
                printf("FILTER %d %d\n",i,position.filter_ms);
                continue;
            }
            if(i>=transfer && ch>='a' && ch<='e'){
                position.integral_pct=50+25*(ch-'a');
                printf("INTEGRAL %d %u\n",i,position.integral_pct);
                continue;
            }
            if(ch!='K'){reason=1;goto release;}
            last=esp_timer_get_time();
        }
        if((unsigned)(esp_timer_get_time()-last)>250000){reason=2;break;}
        Attitude a;
        balance_read(&a);
        Sample r={.pitch=lroundf(a.pitch*5729.58f),.rate=lroundf(a.rate*5729.58f)};
        Sample *prev=i?&log[(i-1)%CAP]:&idle;
        if(a.samples<=IMU_ZERO || fabsf(a.roll)>((mirror||park_only)?.58f:.51f) ||
           (park_only ? abs(r.pitch)>6500 :
           (nose ? (r.pitch>(lift?6500:6300) || r.pitch<(lift?-3000:-2800))
                 : (r.pitch<(lift?-6300:-6100) || r.pitch>(lift?3000:2800))))){reason=8;break;}
        if(i>=transfer && park_tick<0 && (abs(r.pitch)>3000 || fabsf(a.roll)>.20f)){reason=8;break;}
        if(requested && !stroke.duration && i>=unload && park_tick<0){
            park_tick=i;
            for(int j=0;j<4;j++)origin[j]=extension(&p->joints,prev,j);
            memset(integral,0,sizeof integral);
            printf("PARKING %d\n",i);
        }
        bool down=park_tick>=0;
        if(diagonal && (!i || i==park_tick))heading=park_heading(&a);
        bool folding=diagonal && (down || i<unload);
        if(down && i-park_tick>=PARK_FINISH){
            printf("PARK_END %d\n",i);
            reason=1;
            break;
        }
        float targets[4]={0};
        if(folding){
            if(!park_step(down?i-park_tick:i,down,origin,&p->joints,prev,&r,cmd,integral)){reason=5;break;}
        }else if(lift){
            /* S3 侧先用差速调整轮轴朝向，再从新的轮角原点计算轮位移。 */
            int t=i-(mirror?650:0);
            if(t<=0){
                wheel_zero=prev->angle[wheel];
                float u=smooth((i-50)/95.f)*smooth((585-i)/95.f);
                r.ref=(nose?23.f:-20.f)*u;
                r.differential=(nose?99.f:-158.f)*u;
            }else{
                int back=nose?offset(prev->angle[wheel],wheel_zero):offset(wheel_zero,prev->angle[wheel]);
                int front=nose?offset(prev->angle[1],p->joints.travel[1]):
                          mirror?-offset(prev->angle[0],p->joints.travel[0]):offset(prev->angle[3],p->joints.travel[2]);
                if(t>1040 && front>610 && back>=(mirror?1660:1010)){reason=14;break;}
                if(t==3040){reason=6;break;}
                float rear=595*smooth((t-80)/1020.f)*smooth((2910-t)/1020.f);
                targets[mirror?2:0]=5*rear/595;
                targets[rear_joint]=rear;
                targets[mirror?0:2]=rear*1.035294f+180*smooth((t-960)/395.f)*smooth((2280-t)/380.f);
                if(mirror && t>70 && t<325){r.ref=-51;r.differential=79;}
                if(!mirror && t>90 && t<170)r.ref=114;
                if(t>415 && t<1830){
                    r.ref=(t>1120 && (mirror?a.roll>.34f:a.roll<-.28f))?-84:-46;
                    r.differential=mirror?-r.ref:r.ref;
                }
            }
        }else if(!diagonal && !direct && !mirror){
            /* 第 33 次。收回深折侧，过渡点前预填十拍轮轴历史。 */
            float progress=smooth((i-85)/1480.f);
            float finish=smooth((i-1630)/435.f);
            targets[0]=-911+1031*progress-120*finish;
            targets[1]=1728-1698*progress-30*finish;
            targets[2]=targets[3]=-3*(1-progress);
            if(i>155 && i<1610){
                r.ref=-86;
                r.differential=50;
            }
        }else if(!diagonal && !direct){
            /* 第 28 次。先收支撑侧，再回收 S4/S5，按轮板占空比卸掉速度环积累。 */
            int t=i-1240;
            float u=smooth((i-80)/1080.f);
            float progress=smooth((t-85)/1480.f);
            float finish=smooth((t-1630)/435.f);
            targets[2]=-870+990*progress-120*finish;
            targets[3]=1720-1690*progress-30*finish;
            targets[0]=targets[1]=-3*(1-progress);
            if(t<0){
                for(int j=0;j<4;j++)targets[j]=start[j]*(1-u)+targets[j]*u;
                if(i>105 && i<1140){r.ref=-29;r.differential=-4;}
            }
            if(t>0 && t<1610){
                r.ref=-83;
                r.differential=-49;
            }
        }
        if(nose && i<transfer){r.ref=-r.ref;r.differential=-r.differential;}
        if(mirror && !lift && i<transfer){
            int a0=prev->duty[0],b0=prev->duty[1];
            r.ref-=(a0+b0)*.045f;
            r.differential-=(b0-a0)*.045f;
        }
        if(diagonal && i==unload)printf("UPRIGHT %d %d %d\n",i,r.pitch,(int)(5729.58f*a.roll));
        if(i==transfer){
            printf("BALANCING %d %d %d\n",i,r.pitch,r.rate);
        }
        bool steering=diagonal && !park_only && (down || i<PARK_FINISH+200);
        if(steering){
            int k=down?i-park_tick:i;
            float err=park_steer(&r,&a,heading,k,down);
            if(k%25==0)printf("Y %d %d\n",i,(int)lroundf(5729.58f*err));
        }
        bool balancing=i>=transfer && (!down || i-park_tick<PARK_LAND);
        if(balancing){
            wheel_output(&r,feedback.reference,&history,steering,&yaw_origin);
        }
        bool moving=stroke.duration!=0;
        if(!folding && !lift && (direct || i>=unload)){
            for(int j=0;j<4;j++){
                int q=extension(&p->joints,prev,j);
                if(q< -36 || q>(moving ? 870 : 36)){reason=7;goto release;}
                if(abs(prev->speed[j])>250){reason=5;goto release;}
                cmd[j/2].sequence=i;
                cmd[j/2].amplitude[j%2]=0;
            }
            if(moving && !stroke_step(&stroke,i,&p->joints,prev,cmd,&position,&r)){reason=6;break;}
        }else if(!folding)for(int j=0;j<4;j++){
            int k=j+j/2,sign=j==1||j==2?1:-1;
            int pos=offset(prev->angle[k],p->joints.travel[j]);
            int joint=j^nose;
            int low=lift?(mirror?-175:-92):mirror?(joint==2?-1000:joint==0?-570:-250):(joint==0?-980:-118);
            int high=lift?865:joint==rear_joint?1835:mirror && joint==1?965:400;
            if(sign*pos<low || sign*pos>high || abs(prev->speed[j])>(lift?660:mirror?1030:810)){reason=5;goto release;}
            if(i>=transfer && abs(pos)>(mirror?115:36)){reason=7;goto release;}
            float target=targets[joint];
            float error=target-sign*pos;
            float peak=lift ? 4.65f : (joint==rear_joint ? 6.69f : mirror && i<1300 && joint<2 ? 4.32f : 3.15f);
            if(!lift && joint==rear_joint && error< -242)error=-242;
            float damping=.00085f;
            if(lift && joint==rear_joint && sign*prev->speed[j]>230)damping=.0035f;
            if(!lift && joint==rear_joint && pos>150 && sign*prev->speed[j]<-160)
                damping=mirror?.006f:.0058f;
            float effort=.028f*error-damping*sign*prev->speed[j]+integral[j];
            if(fabsf(effort)<peak)integral[j]+=.00033f*error;
            float v=-sign*effort;
            JointFrame *c=cmd+j/2;
            c->sequence=i;
            c->phase[j%2]=p->joints.phase[j]-224*pos+(v<0?-16384:16384);
            if(j==3 && (mirror || !lift))c->phase[j%2]+=s5_correction(prev->angle[4]);
            c->amplitude[j%2]=lroundf(fminf(peak,fabsf(v))*smooth(i/80.f)*smooth((unload-i)/100.f)/.030f);
        }
        bool drive=diagonal || !direct || i>=transfer;
        if(!exchange(i,cmd,&r,drive?BENCH_MODE:0)){reason=3;break;}
        log[i%CAP]=r;
        n++;
        if(r.valid!=(drive ? 63 : 15)){reason=4;break;}
        if(folding && i%10==0)
            printf("F %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d\n",i,r.pitch,(int)(5729.58f*a.roll),
                   extension(&p->joints,&r,0),extension(&p->joints,&r,1),extension(&p->joints,&r,2),extension(&p->joints,&r,3),
                   r.wheel[0],r.wheel[1],r.ref-r.differential,r.ref+r.differential,
                   cmd[0].amplitude[0],cmd[0].amplitude[1],cmd[1].amplitude[0],cmd[1].amplitude[1],r.duty[0],r.duty[1]);
        if(down && !balancing){vTaskDelayUntil(&tick,2);continue;}
        if(i>=transfer-10){
            if(!wheel_feedback(&feedback,&history,&position,&r,&a,folding,
                               down ? i-park_tick : PARK_END-i) && i>=transfer-1){reason=9;break;}
        }
        /* 同步保留两轮解绕计数和每秒 500 拍的平方和，避免低频遥测混叠。 */
        if(i>=transfer){
            int values[4]={r.ref,r.ref-last_ref,r.rate,r.wheel[0]+r.wheel[1]};
            last_ref=r.ref;
            for(int j=0;j<4;j++)power[j]+=(float)values[j]*values[j];
            if((i-transfer+1)%500==0){
                printf("N %d",i);
                for(int j=0;j<4;j++){
                    printf(" %d",(int)lroundf(10*sqrtf(power[j]/500)));
                    power[j]=0;
                }
                printf("\n");
            }
            if(i%10==0)printf("Q %d %d %d %d %d %d\n",i,history.wheel_sum[0],history.wheel_sum[1],r.pitch,r.rate,r.ref);
        }
        if(i>=transfer && i%25==0)
            printf("T %d %d %d %d %d %d %d\n",i,r.pitch,r.rate,r.wheel[0],r.wheel[1],r.ref,reason);
        if(i>=transfer && (i%100==0 || (moving && (i-stroke.start)%10==0)))
            printf("J %d %u %u %u %u %u %u\n",i,r.enabled,r.valid,r.angle[0],r.angle[1],r.angle[3],r.angle[4]);
        if(lift && i%25==0)printf("W %d %d %d\n",i,offset(wheel_zero,prev->angle[wheel]),r.angle[wheel]);
        if((!diagonal && !direct && (lift || i<unload+10)) && i%25==0)printf("A %d %d\n",i,(int)(5729.58f*a.roll));
        if((!diagonal && !direct && (lift || i<unload+10)) && i%25==0)printf("E %d %d %d %d %d\n",i,cmd[0].amplitude[0],cmd[0].amplitude[1],cmd[1].amplitude[0],cmd[1].amplitude[1]);
        if((!diagonal && !direct && (lift || i<unload+10)) && i%10==0)printf("R %d %d %d %d %d %d %d %d %d %d %d %d %d %d\n",i,r.pitch,r.rate,r.angle[0],r.angle[1],r.angle[3],r.angle[4],r.wheel[0],r.wheel[1],r.ref,r.enabled,r.valid,(int)targets[lift?2:0],(int)targets[1]);
        vTaskDelayUntil(&tick,2);
    }
release:
    can_send(STOP_ALL,NULL,0);
    vTaskDelay(30);
    can_flush();
    command(p,0,cmd);
    bool ok=exchange(0,cmd,&idle,false)&&!idle.enabled&&idle.valid==15;
    ok=wheels_off("OFF",&idle)&&ok;
    if(diagonal && reason==1 && park_tick>=0 && n-park_tick==PARK_FINISH){
        if(!park_aligned(&p->joints,&idle))reason=7;
        else if(standby && ok){
            printf("PARKED %d",n);angles(&idle);
            if(park_wait(p,current)){
                free(log);
                return true;
            }
        }
    }
    board_counters();
    printf("STOP %d %d %d",n,ok,reason);angles(&idle);
    if(!diagonal || reason!=1)for(int i=n>CAP?n-CAP:0;i<n;i++){
        Sample *r=log+i%CAP;
        printf("D %u %u %u",r->us-log[(n>CAP?n-CAP:0)%CAP].us,r->enabled,r->valid);
        for(int j=0;j<4;j++)printf(" %d",r->speed[j]);
        angles(r);
        printf("B %d %d %d %d %d %d\n",i,r->pitch,r->rate,r->wheel[0],r->wheel[1],r->ref);
        if(i%100==0)vTaskDelay(1);
    }
    free(log);
    return false;
}

static void recover_pose(const Plan *p,Sample idle)
{
    while(recover_cycle(p,&idle))puts("RESUMING");
}
