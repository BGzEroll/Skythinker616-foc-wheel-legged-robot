# 轮腿车仿真

在 MATLAB 中打开 [matlab](matlab/) 目录，运行 `replay_spatial` 即可循环查看穿梁、左轮爬坡和原地跳跃。

| 工程 | 适用场景 | 重新求解 |
| --- | --- | --- |
| [三维主模型](matlab/README.md) | 左右腿独立运动、侧倾、双轮接地 | 在 `matlab/` 运行 `start_spatial` |
| [平面对照](matlab/平面对照/) | 对照原作者的五连杆控制，观察启停和纵向平衡 | 在 `matlab/平面对照/` 运行 `start_simulation`、`start_course` 或 `start_jump` |

![左轮爬上 10 mm 坡台，右轮保持平地接触](matlab/预览/spatial_ramp.png)

[FreeCAD 装配](../模型/README.md) · [仿真结果](matlab/结果/) · [回放截图](matlab/预览/)
