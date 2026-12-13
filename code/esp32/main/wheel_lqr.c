#include "wheel_lqr.h"
#include "wheel_gains.h"

void wheel_lqr(float length, float cruise, const float error[33], float command[6])
{
    int j = length > height[1];
    float u = (length - height[j]) / (height[j+1] - height[j]);
    if (u < 0) u = 0;
    if (u > 1) u = 1;
    for (int r = 0; r < 6; r++) {
        float a = equilibrium[j][r], b = equilibrium[j+1][r];
        for (int k = 0; k < 33; k++) {
            a -= gain[j][r][k] * error[k];
            b -= gain[j+1][r][k] * error[k];
        }
        command[r] = a + u * (b - a);
        if (r == 2 || r == 5) command[r] += cruise;
    }
}
