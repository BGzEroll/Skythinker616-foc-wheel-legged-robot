/* 500 Hz 双轮台架。虚拟位置 z = r (theta + pitch/b)，单位 mm。 */
/* 12 s 起步，八段各 7 s，最后继续保持 23 s。 */
enum { SETTLE_END=45500 };
static Motion motion(int tick)
{
    static const int pos[]={0,6,0,-6,0,4,0,-4,0};
    int k=tick-6000;
    if(k<0 || k>=28000)return (Motion){0};
    int j=k/3500;
    float h=.54f, t=fminf(1,(k%3500)*.002f/h), s=1-t;
    float d=pos[j+1]-pos[j];
    /* 七次轨迹，两端速度、加速度、加加速度为零。 */
    float x=pos[j]+d*t*t*t*t*(35+t*(-84+t*(70-20*t)));
    float w=d/(32.5f*h), v=w*140*t*t*t*s*s*s;
    float acc=w*420*t*t*s*s*(1-2*t)/h;
    float jerk=w*840*t*s*(1-5*t*s)/(h*h);
    const float a=58.f, b=.325f;
    float theta=x/32.5f-acc/a, omega=v-jerk/a;
    return (Motion){x,theta,omega,b*acc/a,b*jerk/a};
}
