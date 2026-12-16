#include "wheel_lqr.h"
#include "wheel_gains.h"

#include <math.h>

/* 写出两根小腿的速度约束，再按虚功相等把摆动力矩、轴向力分配给髋电机。 */
static void vmc(const float hub[2], float cmd[2])
{
    float u = hub[0], d = hub[1], r2 = u*u + d*d;
    float t = cmd[0]/r2, f = cmd[1]/sqrtf(r2);
    float fx = d*t + u*f, fd = -u*t + d*f;
    float hx[2], hd[2];
    for (int j=0; j<2; ++j) {
        float sign = j ? -1 : 1;
        float x = u - sign*half_span;
        float g = x*x + d*d;
        float a = (g + thigh*thigh - shin*shin)/(2*g);
        float b = sign*sqrtf(thigh*thigh/g - a*a);
        hx[j] = (x - a*x - b*d)/(b*g);
        hd[j] = (d - a*d + b*x)/(b*g);
    }
    float det = hx[0]*hd[1] - hd[0]*hx[1];
    cmd[0] = (fx*hd[1] - fd*hx[1])/det;
    cmd[1] = (fd*hx[0] - fx*hd[0])/det;
}

void wheel_lqr(float length, float cruise, const float error[35],
               const float hub[4], float command[6])
{
    int j = length > height[1];
    float u = (length - height[j]) / (height[j+1] - height[j]);
    if (u < 0) u = 0;
    if (u > 1) u = 1;
    for (int r = 0; r < 6; r++) {
        float a = equilibrium[j][r], b = equilibrium[j+1][r];
        for (int k = 0; k < 35; k++) {
            a -= gain[j][r][k] * error[k];
            b -= gain[j+1][r][k] * error[k];
        }
        command[r] = a + u * (b - a);
        if (r == 2 || r == 5) command[r] += cruise;
    }
    vmc(hub, command);
    vmc(hub+2, command+3);
}
