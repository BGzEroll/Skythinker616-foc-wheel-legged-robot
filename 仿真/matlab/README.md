# MATLAB 多体仿真

将 MATLAB 当前文件夹设为 `仿真/matlab`。已在 R2025b 验证。回放已有结果只需 MATLAB，重新求解三维模型还需 Control System Toolbox。

当前模型按[实车尺寸](../../模型/README.md#轮距)使用 **184 mm 轮距**。双胎外宽 210 mm，内侧净距 158 mm，半轮距 92 mm。三维接触和主动调平使用同一轮距，平面对照合并左右刚体时计入相应的横向惯量。历次实测日志仍保留采集时的参数。

## 正式固件与实测

- [摇杆跟随和动态调平](摇杆联调.md) 用 `rover_stick` 复算四版连续反拨、双轴输入及姿态表现。

- [v1.8.2 动态操控](动态操控.md) 用 `rover_motion` 核对加速度前馈，用 `rover_dynamic` 复算里程、转向及俯视画面。

- [v1.8.0 双输入与六输入 LQI](联合控制.md) 用 `rover_lqi` 生成主控增益，包含全行程和移动实测。

- [v1.7.0 关节本地 FOC](关节本地FOC.md) 用 `joint_foc` 复算 10 mm 伸缩、平衡与六板锁存余量。

- [v1.6.1 六板联调](六板联调.md) 用 `servo_six` 复算双轮低速换向与实车低位起停。
- [v1.6.0 轮速伺服](速度伺服.md) 用 `servo_report` 复算双轮架空对照、四阶波动与上层 LQI 局部稳定性。

- [轮腿协同与主动调平](主动调平.md) 包含联合反馈设计、实车偏载和升降记录。

- [对角起停](对角起停.md#正式固件网页实测) 包含三轮网页起停记录、左右腿实测和停车回读。
- [双轮回稳与 VMC](双轮回稳与VMC.md) 记录增益设计与回放命令。[静止调参](静止调参.md) 对照低位滤波和位置积分。
- [VMC 全行程](VMC实机.md) 包含关节标定、实拍和伸长曲线。[倒地恢复](倒地恢复.md) 为单独的台架试验。
- 从仓库根目录执行 [`./code/check.sh`](../../code/check.sh) 可直接核对随附向量，无需重新求解。

## 支架试锁与固定腿 LQR

用 `stand_repeat` 核对悬空保持重复性。用 `stand_load` 和 `stand_load(false)` 对照装电池和不装电池的静态负载。用 `fixed_leg_lqr` 复算五档固定腿反馈矩阵和 75、84 mm 下的双速率时延。见[低姿态试验](低姿态试验.md)。实机记录见[支架试锁](支架试锁.md)。

## 主控管理与采集 v1.5.0

用 `hub_params` 读取 ESP32 快照，或用 `[S,m]=hub_study();` 从双轮实测重新辨识并仿真。见[主控调参](主控调参.md)。

## v1.4.2 轮速精调

运行 `wheel_search(false);`、`wheel_search(true);` 扫描参数，`tune_report`、`bus_bench("fine")` 复算台架数据，`wheel_margin` 核对小信号裕量。用 `[S,T]=vmc_study("fine");` 重做整车仿真，`export_wheel_lqr` 导出当前增益。见[轮速精调](轮速精调.md)。

## 历史 12 V 轮板与整车 VMC

运行 `bus_bench` 复算架空平台速度，`[S,T]=vmc_study("bus");` 辨识 v1.3.0 并仿真。详见[12 V 实测与仿真](轮板12V.md)。

## 历史 20 kHz 轮板与 VMC

运行 `wheel_bench` 复算轮板实测，`[S,T]=vmc_study;` 运行原 v1.2.0 的 500 Hz 虚拟腿控制。详见[轮板测试与 VMC](轮板20kHz.md)。

## 历史轮速闭环试验

运行 `[S,T]=speed_study;` 复算[架空辨识和整车 LQR](轮速闭环.md)。此路径使用轮速指令。下方原有六路力矩仿真入口保持不变。

## 三维仿真

| 操作 | 命令 |
| --- | --- |
| 循环播放已有结果 | `replay_spatial` |
| 重新求解 14 秒并播放 | `[S,metrics] = start_spatial;` |
| 核对质量矩阵、自由落体和关节闭合 | `check_spatial(S)` |
| 将积分步长减半复核 | `[U,m2] = spatial_report(run_spatial(0.00025),'spatial_fine');` |

回放可选「全程」「单侧爬坡」「只看跳跃」。拖动进度条暂停，起跳和落地自动慢放至 0.1 倍。重新求解会更新[同名结果](结果/三维/)。

### 参考结果

车辆双向通过 160 mm 限高梁，左轮越过 10 mm 坡台，回到起点后原地跳跃。

| 指标 | [0.5 ms](结果/三维/spatial_metrics.csv) | [0.25 ms](结果/三维/spatial_fine_metrics.csv) |
| --- | ---: | ---: |
| 过梁最小净空 | 4.957 mm | 4.957 mm |
| 立柱单侧最小余量 | 18.879 mm | 18.879 mm |
| 左右轮轴下伸量最大差 | 10.015 mm | 10.015 mm |
| 最大侧倾 | 0.2046° | 0.2048° |
| 双轮离地峰值 | 12.93 mm | 13.01 mm |
| 连续腾空时间 | 101.5 ms | 101.5 ms |
| 落地支撑力峰值 | 36.38 N | 35.80 N |

净空每 5 ms 按刚体包围盒检查，横梁不施加碰撞力。离地高度取两轮间隙中的较小值，落地支撑力取两轮法向力之和。[穿梁截图](预览/spatial_gate.png) · [跳跃截图](预览/spatial_jump.png)

### 参数与限制

- [三维动力学](spatial_dynamics.m) 使用 11 个刚体、12 个广义坐标和独立轮地接触。[控制器](spatial_gain.m) 每 2 ms 根据腿长插值 LQR 增益，假定状态和路面已知。
- [参数](spatial_params.m) 中单髋限幅 ±0.22 N·m，单轮限幅 ±0.04 N·m。电机限流、转速特性、轮胎刚度和摩擦尚未实测标定。仿真跳高和冲击力仅供方案比较。
- 轨迹 CSV 使用 SI 单位，角度为 rad。`L/R` 对应左右，`gap` 为轮地间隙，负值表示弹性压入，`normal` 为法向力。MAT 另存参数、质心和回放位姿。

## 平面对照

切换到 [平面对照](平面对照/) 目录。求解需要 Simulink、Simscape 和 Simscape Multibody。模型沿用[原作者工程](../../资料/foc-wheel-legged-robot/matlab/)的控制框架，左右合并为 6 组刚体，两轮同步过坡。接触与控制参数有别于三维模型。

| 场景 | 回放 | 重新求解 |
| --- | --- | --- |
| 平路启停 · 5 s | `replay_robot('drive',true)` | `T = start_simulation;` |
| 障碍往返 · 12 s | `replay_robot('course',true)` | `T = start_course;` |
| 往返加跳跃 · 14 s | `replay_robot('jump',true)` | `T = start_jump;` |

[平面结果](结果/平面/)中的轨迹按 5 ms 导出。复核落地力峰值请用 `jump.mat` 中的原始信号 `rawN`。[响应图](预览/course_response.png) · [跳跃指标](结果/平面/jump_metrics.csv) · [许可证](LICENSE)

## 更新 FreeCAD 模型后

1. 将[质量与惯量](../../模型/参数与核查/质量与惯量.csv)和[实测与推算参数](../../模型/测量记录/实测与推算参数.csv)分别复制到 [输入](输入/)，命名为 `inertia.csv` 和 `parameters.csv`。
2. 外形有变时，将[总装](../../模型/README.md)恢复到 33° 并保存，用 FreeCAD 自带的 Python 运行 [export_cad.py](工具/export_cad.py) 更新两套网格。
3. 三维工程运行 `start_spatial`。平面工程在其目录依次运行 `build_robot`、`build_course`、`build_jump` 和 `check_inertia`。前三步会覆盖生成的 SLX，最后一步核对[刚体参数](结果/平面/rigid_bodies.csv)。

若修改连杆轴距，先更新平面工程的 [leg_func_calc.m](平面对照/leg_func_calc.m) 并重新生成腿部函数。若修改装配层级或参考姿态，还需核对刚体与网格的映射。
