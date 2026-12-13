# ESP32 电机管理

ESP32-WROOM-32 使用 GPIO33 TX、GPIO32 RX 接入 1 Mbit/s 经典 CAN。主板接入 2.4 GHz Wi-Fi 后在串口（115200）打印网页地址。管理页及脚本全部嵌入主板固件，浏览器无需联网。

## 源码布局

- `main/main.c` 启动各模块，`wifi.c` 连接网络，`config.c` 读写 NVS 位置表。
- `main/can.c` 负责 TWAI 收发和协议请求，`motor.c` 管理设备发现、动态槽位和通信测试，`upgrade.c` 校验镜像并逐台升级。
- `main/web.c` 提供 HTTP 和 WebSocket 接口。页面、样式和脚本分别在 `web/index.html`、`web/style.css`、`web/app.js`。修改这些文件后重新构建主板固件即可。

## 构建

使用 ESP-IDF 6.1.1 的 ESP32 环境。在本目录第一次构建前，将 `main/wifi_local.example.h` 复制为 `main/wifi_local.h`，填写本机网络信息。该文件和 build 目录已忽略。编译出的固件中含连接凭据，请勿公开分发。

```sh
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

串口路径仅适用于本地串口。当前台架的 USB/IP 服务持有 USB 连接，勿为使用该示例将其断开。分区表针对 4 MiB Flash，工厂应用从 0x10000 开始，NVS 在 0x3F8000。只更新应用不擦除 NVS。

## 网页

- 每 2 秒自动发现，升级和时序测试期间暂停扫描。列表显示完整 UID、24 位 CAN 地址、应用版本、引导版本、硬件号和实际槽位。
- 在设备列表点闪灯，识别实物后再绑定。位置保存在 ESP32 的 NVS，允许离线解绑。未绑定板可以升级，不能参与实时反馈。
- 选择 [STM32 应用](../stm32/README.md) 后勾选设备。选择旧版本会选中低于镜像版本的板及引导模式设备。浏览器确认后一次上传，ESP32 在 RAM 中保留一份固件，依次处理各目标，失败项单独显示。上传完成后刷新网页可查看进度，主板掉电会丢失任务。
- 升级期间确保所有电机停止。固件只在可信局域网使用，HTTP 接口未设登录。CRC32 用于传输校验，固件来源由操作者确认。
- 通信测试发送两组禁用的零电压帧，统计 1,000 个周期内序号匹配的反馈。频率按提交组数和实际用时计算，不代表电机控制环频率或每帧都按时到达。

## 接口

| 方法 | 路径 | 用途 |
|---|---|---|
| GET | /api/status | 状态快照 |
| WebSocket | /ws | 发 ? 获取相同快照 |
| POST | /api/scan | 立即发现并恢复槽位 |
| POST | /api/blink?uid=… | 闪灯 3 秒 |
| POST | /api/bind?uid=…&slot=1 | 绑定 1 至 6，0 解绑 |
| POST | /api/update?uid=…,…&crc=1234ABCD | 请求体为原始应用 bin，CRC32 为 8 位十六进制 |
| POST | /api/recover?uid=… | 重复请求目标进入引导，配合重启使用 |
| POST | /api/sample | 一秒通信测试 |

UID 用 3 个寄存器按地址升序各写 8 位十六进制。POST 返回 202 表示任务被接收，完成状态见 busy、message 和 results。多目标以英文逗号分隔，最多 6 个。忙时返回 409。网页只负责提交和显示，CAN 收发由独立任务串行处理。
