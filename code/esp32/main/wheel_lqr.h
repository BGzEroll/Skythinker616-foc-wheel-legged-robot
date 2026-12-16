#pragma once

/* 500 Hz 插值 LQR + 五连杆 VMC。length 为目标腿长，cruise 为平移目标折算轮速。
 * hub 为实测左右轮轴 [前移, 下伸]，单位 m。35 维误差顺序见 vmc_augmented.m。
 * 输出前髋、后髋、车轮，先左后右，单位 N·m、N·m、rad/s。
 * 仅用于有效腿形下的控制计算，不使能驱动或发送 CAN。 */
#ifdef __cplusplus
extern "C" {
#endif
void wheel_lqr(float length, float cruise, const float error[35],
               const float hub[4], float command[6]);
#ifdef __cplusplus
}
#endif
