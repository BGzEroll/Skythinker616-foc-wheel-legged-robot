/* 用 export_wheel_lqr 生成的 lqr_vectors.csv 从标准输入校验。 */
#include <math.h>
#include <stdio.h>
#include "wheel_lqr.h"

int main(void)
{
    float row[41], y[6], worst = 0;
    int n = 0;
    while (scanf("%f", row) == 1) {
        for (int j = 1; j < 41; ++j)
            if (scanf(",%f", &row[j]) != 1) return 1;
        wheel_lqr(row[0], row[1], row+2, y);
        for (int j = 0; j < 6; ++j) {
            float e = fabsf(y[j] - row[35+j]);
            if (!isfinite(e)) return 1;
            if (e > worst) worst = e;
        }
        n++;
    }
    printf("%d vectors, max absolute error %.8g\n", n, worst);
    return n != 101 || worst > 1e-5f;
}
