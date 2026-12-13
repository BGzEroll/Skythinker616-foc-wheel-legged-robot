#pragma once
#include <stdbool.h>

typedef struct {
    unsigned id, samples, evaluations;
    bool wheel_dirs;
    float pitch, rate, roll, accel_norm, bias, reference;
    int wheel_prev[2];
    int wheel_sum[2];
} Balance;

void balance_begin(Balance *b);
void balance_imu(Balance *b);
void balance_preview(Balance *b, const int *angles, const int *speeds, const int *signs);
float fixed_lqr(float length, float angle, float rate, float pitch, float pitch_rate, float previous);
