# ESP32 电机管理

ESP32-WROOM-32 通过 GPIO33（TX）和 GPIO32（RX）接入 1 Mbit/s 经典 CAN。网页嵌入固件，修改 [web/](web/) 后需重新构建。

## 构建与连接

使用 ESP-IDF 6.1.1。在本目录将 `main/wifi_local.example.h` 复制为 `main/wifi_local.h`，填写 2.4 GHz Wi-Fi 信息。编译产物含连接凭据，请勿公开分发。

```sh
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

串口命令适用于本地连接，使用 USB/IP 时保留现有连接。联网后从串口（115200）查看网页地址。网页未设登录，仅在可信局域网使用。

## 网页操作

- **扫描**　主板空闲时约每 2 秒广播一次，收集电机板应答并逐板核对 UID。升级和通信测试期间暂停扫描。
- **绑定**　点「闪灯」确认位置后绑定。ESP32 将 UID 和位置保存在 NVS，电机板重启后自动恢复槽位。未绑定板可升级。
- **升级**　电机停转后选择 [APP 镜像](../stm32/app/README.md)，勾选目标并保持供电。「选择旧版本」会勾选版本较低的板和引导模式下的板。主板逐台升级，擦除前核对 UID，重启后核对 UID 和版本。
- **通信测试**　以 500 Hz 发送 1,000 组禁用驱动的零指令，统计发送频率和同周期反馈数。同步读取 MPU6050 并显示固定腿 LQR 预估值。先保持静止 0.4 秒供陀螺仪估计零偏。

改版 WROOM 板使用 GPIO21 / GPIO22（SDA / SCL），400 kHz，地址 0x68。每拍读取 14 字节，互补滤波估计俯仰。状态的 balance 字段为最近一次测试结果。后 800 拍只在两轮同拍反馈时计算一次固定腿反馈，采用预设腿长 145 mm、上一拍指令零，机械方向为零的轮不计入反馈。轴向与平衡零点待定向标定，预估值不下发。此功能没有自动起立或平衡接管入口。详见[支架试锁](../../仿真/matlab/支架试锁.md)。

## 接口

| 方法 | 路径 | 用途 |
|---|---|---|
| GET | `/api/status` | 状态快照 |
| WebSocket | `/ws` | 发送 `?` 获取相同快照 |
| POST | `/api/scan` | 扫描并恢复槽位 |
| POST | `/api/blink?uid=…` | 闪灯 3 秒 |
| POST | `/api/bind?uid=…&slot=1` | 绑定槽位 1–6，0 解绑 |
| POST | `/api/update?uid=…,…&crc=1234ABCD` | 请求体为原始应用 bin，CRC32 为 8 位十六进制 |
| POST | `/api/recover?uid=…` | 持续发送进入引导请求，配合复位使用 |
| POST | `/api/sample` | 执行通信测试 |

UID 按寄存器地址升序拼接为 24 位十六进制。批量升级最多 6 台，UID 用英文逗号分隔。POST 返回 202 表示已接收，409 表示总线忙。

在 `results` 中按 UID 查看升级结果。`progress == 100` 表示成功，失败时查看 `phase` 和以下字段。

| 字段 | 含义 |
|---|---|
| `error` | 0 无应答错误，1–5 依次为帧格式、状态、偏移、Flash 擦写、镜像校验错误。−1 应答超时，−2 应答中的累计接收长度不符 |
| `offset` | 写入失败帧的字节偏移，其他阶段为 −1 |
| `received` | 已确认字节数，未收到应答时为 −1 |

## 参数和架空实验

先升级 ESP32，再升级目标电机板应用到 v1.5.0。旧应用仍可扫描、闪灯和升级。ESP32 在 NVS 的 motors/setup1 保存六槽 UID 和参数。第一次启动从 slots 迁移，只给已知两轮填入精调值。解绑保留该 UID 的电机参数，清除安装方向和机械零点。更换电机但沿用板卡时，必须重新标定。

在「电机参数」中选择槽位，修改后点击「临时应用」。确认运行值后可以保存，或恢复已保存值。ESP32 和 STM32 任一端重启，或失联后重新发现，均会下发已保存组。定期扫描会保留在线板的临时值。管理页对关节只提供参数和测角，方向为零代表未标定。机械安装字段和相阻抗用于建模或后续整车控制，不参与轮板速度 PI。LQR 匹配按槽位、UID 和除机械方向和机械零点以外的运行参数与原 v1.4.2 基线比较，不会在线改写增益。

| 方法 | 路径 | 作用 |
|---|---|---|
| GET | `/api/params` | 整车快照、运行值 active、已保存值 saved、范围 limits，支持 `?slot=3` |
| POST | `/api/params/apply?slot=3` | 请求体如 `{"kp":37}`，按当前运行组补全并校验 |
| POST | `/api/params/read?slot=3` | 从 STM32 重新读取并核对 CRC32 |
| POST | `/api/params/save?slot=3` | 回读并保存 |
| POST | `/api/params/restore?slot=3` | 重新下发已保存组 |
| POST | `/api/params/import` | 导入整车快照中的 saved，已绑定 UID 须一致，目标板须在线并支持该版本 |
| POST | `/api/experiment?slot=3&mode=sweep` | 单轮架空实验，需请求头 `X-Bench: lifted` |
| POST | `/api/experiment/heartbeat`、`/api/stop` | 实验保活、请求停止，返回 200 |
| GET | `/api/experiment/data`、`/api/experiment/dma` | 空闲时下载最近一轮速度、DMA 记录 |

异步命令返回 202 后轮询 `/api/status` 至 busy 为 0，检查 message、test 和实际运行值。批量导入先向各目标下发并回读，全部成功才保存。中途失败则下一次扫描恢复原已保存组。只在可信网络使用，启动确认头用于避免误触。详见[采集方法](bench/README.md)。
