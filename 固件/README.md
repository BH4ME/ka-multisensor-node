# STM32U073 固件 · v2.8

主控为 STM32U073CBT6。板标见 [BOARD_VERSION](BOARD_VERSION)，设备状态返回 2.8.0。[构建记录](编译产物/构建记录.txt)列出工具版本、占用空间、警告与产物摘要。

## 编译

从当前目录运行。Windows 环境使用 PowerShell 5.1、Python 3.11、CMake 和 CTest 3.20.5、Ninja 1.13.0。PC 测试使用 MSYS2 UCRT64 GCC，ARM 镜像使用 xPack Arm GNU GCC。将相应工具的 bin 目录加入 PATH。

~~~powershell
powershell.exe -NoProfile -File .\build.ps1 -Target pc
powershell.exe -NoProfile -File .\build.ps1 -Target arm
~~~

[构建脚本](build.ps1)会临时映射盘符兼容中文路径。新产物在终端的 Build directory 所指目录内。上述命令不会烧录。

## 代码入口

| 要跟的路径 | 先打开 |
|---|---|
| 主控复位、初始化、轮询和休眠 | [Core/Src/main.c](board/stm32u073/cubemx/Core/Src/main.c) |
| 时钟和引脚 | [CubeMX](board/stm32u073/cubemx/STM32U073CBT6_sensor_node.ioc) · [引脚定义](board/stm32u073/stm32u073_schematic_contract.h) |
| 模块调度与默认周期 | [node_app.c](src/node_app.c) · [node_config.c](src/node_config.c) |
| 受控电源、就绪信号、三路功耗 | [power_manager.c](src/power_manager.c) · [ina3221.c](src/ina3221.c) |
| USB 报文、无线摘要 | [node_protocol.c](src/node_protocol.c) · [node_chirpstack_telemetry.c](src/node_chirpstack_telemetry.c) |
| 主机验证 | [PC 入口](src/main.c) · [测试](tests) |

[编译产物](编译产物)对应本次构建。0x0801C000 起的 16 KiB 是独立日志区，整片擦除前先导出。当前版本禁充。[工程手册第 7～9 页](../KA工程手册.md#p07)列出了断点与采样时序。第三方组件见[许可证目录](许可证/README.md)。
