#pragma once

/* 输入为虚拟腿长、平移目标折算的轮速和 33 维状态误差。
 * 输出顺序为左前髋、左后髋、左轮、右前髋、右后髋、右轮。
 * 髋为 N·m，轮为 rad/s。此函数仅计算反馈，不使能驱动或发送 CAN。 */
void wheel_lqr(float length, float cruise, const float error[33], float command[6]);
