#include "vmc.h"
#include <math.h>
#include <stdio.h>

int main(void)
{
    float x,d,s,f,a,b,t[2],worst=0,position=0;
    unsigned n=0;
    while(scanf("%f,%f,%f,%f,%f,%f",&x,&d,&s,&f,&a,&b)==6){
        float angle[2],u,y;
        for(int j=0;j<2;j++){
            int dir=j ? -1 : 1;
            float dx=x-dir*.03f,r=hypotf(dx,d);
            angle[j]=atan2f(d,dx)-dir*acosf((r*r+.05f*.05f-.105f*.105f)/(.1f*r));
        }
        if(!vmc_position(angle[0],angle[1],&u,&y))return 1;
        position=fmaxf(position,hypotf(x-u,d-y));
        if(!vmc_torque(x,d,s,f,t) || !isfinite(t[0]) || !isfinite(t[1]))return 1;
        worst=fmaxf(worst,fmaxf(fabsf(t[0]-a),fabsf(t[1]-b)));
        LegGeometry g;
        if(!vmc_geometry(angle[0],angle[1],&g))return 1;
        for(int j=0;j<2;j++)
            worst=fmaxf(worst,fabsf(g.radial[j]*f+g.tangent[j]*s/hypotf(u,y)-t[j]));
        n++;
    }
    printf("%u poses/loads, max torque error %.8g Nm\n",n,worst);
    printf("FK peak error %.8g m\n",position);
    return position>1e-6f || (n!=168 && n!=340) || worst>1e-6f || vmc_torque(0,.16f,0,1,t);
}
