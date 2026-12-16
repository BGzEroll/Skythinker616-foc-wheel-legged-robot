#include <math.h>
#include "vmc.h"

bool vmc_torque(float u,float d,float swing,float push,float torque[2])
{
    const float upper=.050f,lower=.105f,half=.030f;
    float l2=u*u+d*d;
    if(!(d>0))return false;
    float inv=1/sqrtf(l2);
    float fx=d*swing/l2+u*push*inv;
    float fd=-u*swing/l2+d*push*inv;
    /* 大腿终点为两圆交点，取膝盖向外的解。
     * 对小腿定长约束求导，H = d(髋角)/d(u,d)。 */
    float h[2][2];
    for(int j=0;j<2;j++){
        int sign=j ? -1 : 1;
        float dx=u-sign*half, r2=dx*dx+d*d;
        float t=(upper*upper-lower*lower+r2)*.5f/r2;
        float c=upper*upper/r2-t*t;
        if(!(c>0))return false;
        float b=sign*sqrtf(c);
        float x=dx*t+d*b, y=d*t-dx*b;
        float cross=b*r2;
        h[j][0]=(dx-x)/cross;
        h[j][1]=(d-y)/cross;
    }
    /* 虚功相等，H' tau = F。 */
    float det=h[0][0]*h[1][1]-h[1][0]*h[0][1];
    if(fabsf(det)<1e-5f)return false;
    torque[0]=(h[1][1]*fx-h[1][0]*fd)/det;
    torque[1]=(h[0][0]*fd-h[0][1]*fx)/det;
    return true;
}

bool vmc_position(float front,float rear,float *u,float *d)
{
    float xf=.030f+.050f*cosf(front), yf=.050f*sinf(front);
    float xr=-.030f+.050f*cosf(rear), yr=.050f*sinf(rear);
    float dx=xf-xr,dy=yf-yr,r2=dx*dx+dy*dy;
    if(!(r2>0 && r2<.210f*.210f))return false;
    float k=sqrtf(.105f*.105f/r2-.25f);
    *u=.5f*(xf+xr)-dy*k;
    *d=.5f*(yf+yr)+dx*k;
    return *d>0;
}
