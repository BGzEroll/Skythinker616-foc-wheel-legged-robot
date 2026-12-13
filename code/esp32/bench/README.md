# 架空轮速和 CAN 测量

## v1.5.0 主控采集

确认车轮悬空且线束固定后，在管理页「架空实验」选择单轮和曲线，或执行以下命令。

```sh
python3 capture.py "$HUB" 3 sweep ./左轮扫频 --lifted
```

HUB 为包含 http 协议的主控地址。槽 3 左轮、6 右轮。sweep 阶跃扫频、cruise 巡航、bus 12 V 分级与脉冲复用同一套[参考曲线](../main/profile.h)。主控在 CAN 任务本地执行 3500 拍，通信任务负责心跳，750 ms 未收到心跳会结束实验。脚本将整车快照、状态、轮速和逐次 DMA 数据保存在新目录。检查 test.stopped 和行数，早停会保留已采集的轮速行。

## 历史 v1.4.2 独立 RAM 实验

复现以下旧版流程需使用提交 `7d0b76d`，该程序不会下发 v1.5.0 运行参数。

此目录是独立的 ESP-IDF 6.1.1 工程，复用主板 CAN 接口，不启动 Wi-Fi。只在两轮架空、线束固定后运行。主板 Flash 保留管理应用。

1. 在管理页核对左右轮 F0756F、ED6597 分别位于槽 3、6，四块关节板均为 v1.0.0、槽 0。保留正式应用镜像。用 [STM32 应用](../../stm32/app/) 构建 v1.4.2，只升级待测轮板。等管理页恢复槽位。
2. 在本目录执行 `idf.py build`。用 esptool 的 `load_ram` 加载 `build/probe.bin`，串口保持打开，115200 波特。不要写入主板 Flash。只有一个轮板为试验版时，程序先进行 50 次禁驱动通信。收到 `READY0`（左）或 `READY1`（右）后，在 5 秒内按下表发送一个 ASCII 字符，不加换行。
3. 主机每 50 ms 发一个 `K`，直到出现 `STOP`。其他字符或 250 ms 没收到心跳会结束实验。两帧命令同序号，每 2 ms 发一组。共 7 秒，先停机，再打印数据。正常结束为 `STOP 3500 1 1`，随后 3500 行 `D` 和 `FINISH`。最后的 1 表示角度数据有效且输出已关闭。
4. 复位主板回到管理应用，上传原版轮板应用。复查六块板的版本和槽位。

| 测量 | 左 | 右 |
|---|---|---|
| [12 V 分级阶跃、回零及单帧脉冲](../../../仿真/matlab/轮板12V.md) | B | C |
| 阶跃及 1～20 Hz 扫频 | L | M |
| 正反向 7.38、10 rad/s 巡航 | H | I |

若两块轮板同时为试验版，程序自动进入六板**禁驱动**测量。临时按 [period.c](main/period.c) 内的地址分槽，500、800、1000 Hz 各测 1000 周期，重复三次，结束后四块关节板恢复槽 0。每行 `CAN` 依次为周期、首末发送时间差、收齐组数、周期内收齐组数、收齐耗时之和、最慢耗时，时间单位均为微秒。

## 数据复算

`python3 extract.py < run.log > tuneL.csv` 提取单轮记录。各列依次为相对发包时刻（µs）、目标速度（0.01 rad/s）、原始角度（4096 计数/圈）、滤波速度（0.01 rad/s）、积分输出（0.01 PWM 计数）、调制幅值、状态、反馈耗时（µs）。[实验记录](../../../仿真/matlab/轮速闭环.md) 列出每版限幅。早期阶跃积分限 35，v1.2.0 为 55，v1.3.0 起为 923。v1.4.2 还限制了积分增量，L/M 用于阶跃和扫频，B/C 用于高速和单帧脉冲。见[轮速精调](../../../仿真/matlab/轮速精调.md)。当前固件执行 L/M 或 H/I 也使用新限幅。

自 v1.2.0 起回放额外包含两组 Q 计数器和 768 条连续 R 记录。使用 `python3 extract.py --dma < run.log > dmapllL.csv` 导出。列含义和查询编号见[轮板协议](../../stm32/README.md)。[新数据](../../../仿真/matlab/轮板20kHz.md) 中 fast 为默认阶跃、pll 为首次巡航、pllSteady 为调整预约点后的巡航复测、fth 为快速滤波阶跃，各自附带 dma 前缀的原始数据。旧版状态 179、51 与新版 129、1 的含义不同。

主板 [wheel_lqr](../main/wheel_lqr.c) 计算 35 维反馈、腿长插值和五连杆 VMC 映射。运行 MATLAB 的 `export_wheel_lqr` 后，从本目录核对 C 和 MATLAB 输出。

```sh
gcc -I../main -Wall -Wextra -Werror -O2 check_lqr.c ../main/wheel_lqr.c -lm -o /tmp/check_lqr
/tmp/check_lqr < ../../../仿真/matlab/结果/精调/lqr_vectors.csv
```

## 支架试锁

在本目录用 `idf.py -B build-stand -DSTAND_BENCH=ON build` 生成独立 RAM 镜像。该程序仅适用于 [stand.c](main/stand.c) 中的六个 UID 和绑定，关节 v1.5.2，车轮禁驱动。先用管理页临时设置关节 SF=0 和本次幅值上限。重新启动管理应用后核对参数已恢复。

加载 RAM 程序后，程序发停机帧，核对六板，完成 60 次零输出交换才打印 READY 和六轴原始角度。串口 115200，在 5 秒内发 [stand_plan.py](stand_plan.py) 生成的 24 字节二进制计划。按 S1、S2、S4、S5 排列四路绝对电角、相对电角位移、幅值，最后为 CRC32。可用下列命令生成无输出预检包。

```sh
python3 stand_plan.py --phase 0 0 0 0 --voltage 0 0 0 0 > dry.bin
```

PC 每 45 ms 发一个 ASCII K，超时 250 ms 或收到其他字符会中止。每 2 ms 交换一次，0.4 s 加力、0.3 s 稳定、0.6 s 移动磁场、0.6 s 保持，再反向执行至释放。相对起点超过 200 个编码器计数、关节速度超过 9 rad/s、超期或反馈异常会退出。STOP 依次给出拍数、关节关闭回读是否成功、退出原因、六轴原始角度。原因 0 正常，1 主机中断，2 心跳超时，3 交换失败，4 状态异常，5 运动越界。随后输出 D 行和 FINISH。时序和数据列见[支架试锁](../../../仿真/matlab/支架试锁.md)。

在 MATLAB 运行 `fixed_leg_lqr` 后，校验四档节点、区间内插值和越界钳位。

```sh
gcc -I../main -Wall -Wextra -Werror -O2 check_fixed.c ../main/fixed_lqr.c -lm -o /tmp/check_fixed
/tmp/check_fixed < ../../../仿真/matlab/结果/固定腿/fixed_vectors.csv
```
