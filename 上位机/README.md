# KA 上位机

| 任务 | 文件 |
|---|---|
| 直接运行 | [Windows 四个程序](Windows/README.md) |
| 安装依赖、运行源码、构建 EXE | [Python 与 Tk 开发环境](源码/README.md) |
| 整板控制台 | [启动脚本](源码/scripts/sensor_node_console_gui.py) · [窗口](源码/host/node_console/gui.py) · [串口](源码/host/node_console/serial_client.py) |
| WS302 风速计 | [启动脚本](源码/scripts/ws302_reader_gui.py) · [界面](源码/ws302_reader/gui.py) |
| 修改字段解析 | [V4 协议](源码/host/node_console/protocol.py) · [固件编码](../固件/src/node_protocol.c) · [互通测试](验证/compare_v4.py) |
| 修改网关接入 | [LoRaWAN 客户端](源码/host/node_console/lorawan_client.py) · [ChirpStack 解码](源码/chirpstack/payload_codec.js) |

先在本地用快照读取状态，再按需要触发采样。Start monitor 会触发测量。当前上位机保留上一轮有效值，分析漏采时请核对原始帧。详见[工程手册第 10～14 页](../KA工程手册.md#p10)。
