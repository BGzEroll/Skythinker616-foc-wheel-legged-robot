/* gcc -O2 -fsanitize=undefined check_foc.c -lm -o /tmp/check_foc */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
static struct { int CCR1, CCR2, CCR3; } compare_regs;
#define TIM2 (&compare_regs)
#include "../app/foc.h"

int main(void)
{
    double worst = 0;
    for (unsigned p = 0; p < 65536; ++p) {
        double x = 6.283185307179586*p/65536;
        double ab = sin(x) - sin(x - 2.094395102393195);
        double bc = sin(x - 2.094395102393195) - sin(x + 2.094395102393195);
        for (int duty = -67; duty <= 67; duty += 67) {
            int a = 0, b = 0, c = 0;
            for (int i = 0; i < 256; ++i) {
                modulate(p, duty*256);
                a += TIM2->CCR1; b += TIM2->CCR2; c += TIM2->CCR3;
                if (abs(TIM2->CCR1-800) > 67 || abs(TIM2->CCR2-800) > 67 ||
                    abs(TIM2->CCR3-800) > 67) return 1;
            }
            worst = fmax(worst, fabs((a-b)/256.0 - duty*ab));
            worst = fmax(worst, fabs((b-c)/256.0 - duty*bc));
        }
    }
    printf("max mean line error = %.6f PWM counts\n", worst);
    return worst > .03;
}
