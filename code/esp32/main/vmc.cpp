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

static bool forward(float front,float rear,float *u,float *d,LegGeometry *g)
{
    float xf=.030f+.050f*cosf(front), yf=.050f*sinf(front);
    float xr=-.030f+.050f*cosf(rear), yr=.050f*sinf(rear);
    float dx=xf-xr,dy=yf-yr,r2=dx*dx+dy*dy;
    if(!(r2>0 && r2<.210f*.210f))return false;
    float k=sqrtf(.105f*.105f/r2-.25f);
    *u=.5f*(xf+xr)-dy*k;
    *d=.5f*(yf+yr)+dx*k;
    if(!(*d>0))return false;
    if(!g)return true;
    // 两条小腿等长约束的微分。每列是一个髋角引起的轮轴位移。
    float a=*u-xf,b=*d-yf,c=*u-xr,e=*d-yr;
    float det=a*e-b*c;
    float f=(xf-.030f)*b-yf*a,r=(xr+.030f)*e-yr*c;
    if(fabsf(det)<1e-7f || fabsf(f)<1e-7f || fabsf(r)<1e-7f)return false;
    float scale=1/(det*sqrtf(g->u*g->u+g->d*g->d));
    g->radial[0]=f*scale*(*u*e-*d*c);
    g->radial[1]=r*scale*(*d*a-*u*b);
    g->tangent[0]=f*scale*(*d*e+*u*c);
    g->tangent[1]=-r*scale*(*d*b+*u*a);
    g->rod=atan2f(b,a);
    return true;
}

bool vmc_position(float front,float rear,float *u,float *d)
{
    return forward(front,rear,u,d,nullptr);
}

bool vmc_geometry(float front,float rear,LegGeometry *g)
{
    return forward(front,rear,&g->u,&g->d,g);
}
