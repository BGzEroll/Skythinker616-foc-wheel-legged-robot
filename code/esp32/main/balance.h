#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { IMU_HZ=200, IMU_ZERO=80, WHEEL_HISTORY=10 };
typedef struct {
    unsigned samples;
    uint32_t stamp;
    float q[4];  /* w,x,y,z，车体坐标系到水平坐标系 */
    float bias[3], accel_norm;
    float pitch, roll, rate, roll_rate, yaw_rate;
} Attitude;
typedef struct {
    unsigned samples, evaluations;
    bool wheel_dirs;
    float reference;
    float aligned_angle, aligned_speed;
} Balance;

typedef struct {
    int wheel_prev[2], wheel_sum[2];
    unsigned count;
    uint32_t us[WHEEL_HISTORY];
    float angle[WHEEL_HISTORY], speed[WHEEL_HISTORY];
} WheelHistory;

#ifdef __cplusplus
extern "C" {
#endif
void attitude_update(Attitude *a, const float accel[3], const float gyro[3], float dt);
void balance_start(void);
void balance_read(Attitude *a);
bool balance_align(Balance *b,WheelHistory *h,uint32_t wheel_us,const Attitude *a,
                     const int *angles,const int *speeds,const int *signs);
void balance_step(Balance *b,WheelHistory *h,uint32_t wheel_us,const Attitude *a,
                     const int *angles,const int *speeds,const int *signs,float previous);
float fixed_lqr(float length, float angle, float rate, float pitch, float pitch_rate, float previous);
#ifdef __cplusplus
}
#endif
