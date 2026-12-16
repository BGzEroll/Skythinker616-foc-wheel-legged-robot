#pragma once
#include <stdbool.h>

/* 单侧五连杆，髋轴中点为原点。u 向前，d 向下，坐标单位 m。
 * 虚拟输入为摆矩 (N m)、伸长力 (N)，输出为前后髋的几何力矩 (N m)。
 * 关节正向沿 +u 转向 +d。此处不包含电机极性或电压换算。 */
#ifdef __cplusplus
extern "C" {
#endif
bool vmc_torque(float u,float d,float swing,float push,float torque[2]);

/* 两大腿机械角由 +u 顺时针转向 +d。取轮轴在两膝连线下方的分支。 */
typedef struct {
    float u,d,rod,radial[2],tangent[2];
} LegGeometry;
bool vmc_geometry(float front,float rear,LegGeometry *out);
bool vmc_position(float front,float rear,float *u,float *d);
#ifdef __cplusplus
}
#endif
