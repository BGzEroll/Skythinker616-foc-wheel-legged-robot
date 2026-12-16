# 轮足机器人固件

[网页起停和腿长调节](esp32/README.md#整车控制) · [实测记录](../仿真/matlab/对角起停.md#正式固件网页实测) · [MATLAB 模型与回放](../仿真/matlab/README.md)

主板上电待机，从网页启动对角折腿起立。双轮自主平衡后默认伸长 25 mm 并[主动调平](../仿真/matlab/主动调平.md)，可调节关节 VMC 伸长量，范围 0–75 mm。关闭网页后主板继续运行。正常停车先回低位，再折腿并确认六轴断驱。

| 工程 | 职责 | 构建产物 |
|---|---|---|
| [ESP32-WROOM-32](esp32/README.md) | 内嵌网页、200 Hz 四元数姿态、500 Hz 平衡与关节控制、六板管理 | `esp32/build/wheel_hub.bin` |
| [STM32F103C6 应用](stm32/app/README.md) | 六板共用 v1.7.0，裸机 C++17、连续测角、20 kHz 本地换相与定点调制 | `stm32/app/build/app-1.7.0.bin` |
| [STM32 引导](stm32/README.md) | 上电引导与 CAN 固件升级 | `stm32/bootloader/build/iap.bin` |

[ESP32 v1.9.2 摇杆联调](../仿真/matlab/摇杆联调.md)包含比例摇杆、速度反向、预摆补偿和行驶中调平。[ESP32 v1.8.2 动态操控](../仿真/matlab/动态操控.md)包含 90° 转身、持续速度换向和行驶中升降。[ESP32 v1.8.0 与六板 v1.7.0 联调](../仿真/matlab/联合控制.md)覆盖起停、相对位移、转向及 0–75 mm 全行程。低位使用双输入 LQI，伸腿后切入六输入联合反馈。网页支持按住行驶和相对移动。

## 安装与标定

1. 用 ESP-IDF 6.1.1 配置主板 Wi-Fi 并[构建烧录](esp32/README.md#构建与连接)。现有主板升级前可在「电机参数」导出整车配置。不要公开包含 Wi-Fi 凭据的镜像。
2. 使用 Arm GNU 工具链执行 `make -C code/stm32/app`。新板先备份 Flash，执行 `make -C code/stm32/bootloader`，用 SWD [安装引导](stm32/README.md#构建与安装)。已有引导的电机板直接从主板网页上传应用。
3. 通过「闪灯」核对槽位。S1–S3 为左前关节、左后关节、左轮，S4–S6 为右前关节、右后关节、右轮。恢复本车对应的参数并核对两轮机械方向。
4. 本车[六板 UID 与低位计数](common/motors.h)由两端共用。关节[电角映射](stm32/app/commutation.h)和 [S5 补偿表](stm32/app/joint_phase.h)在 STM32 端。更换板卡或改变连杆装配后需要重新核对标定。新绑定只确定位置。

## 验证

在仓库根目录执行 `./code/check.sh`，需要 Bash、GCC、G++ 和 Python 3。脚本不连接硬件，覆盖定点调制、姿态与时间对齐、MATLAB 增益、五杆解算、升降轨迹和起停流程。[台架工程](esp32/bench/README.md) 单独构建，日常控制无需加载 RAM 镜像。
