# Windows 程序

下载 [KA_v2.8.zip](https://github.com/BH4ME/ka-multisensor-node/releases/download/v2.8/KA_v2.8.zip)，完整解压。四个程序位于本目录。Git 仓库中保留[源码与打包说明](../源码/README.md)，可执行文件随 Release 分发。

| 程序 | 连接对象 |
|---|---|
| `sensor-node-console-gui.exe` | 整板控制台，读取配置、状态和测量数据 |
| `sensor-node-console.exe` | 整板命令行，适合脚本和日志 |
| `ws302-reader-gui.exe` | 独立的 WS302 风速计，含 Demo |
| `ws302-reader.exe` | 风速计命令行 |

整板用 Serial USB。单独接风速计才用 USB 转 RS485。两个程序不要同时占用同一个 COM 口。默认 MQTT 主机为 localhost，实际部署时填写自己的服务器地址。

在本目录打开 PowerShell 可验证版本与 Demo。

~~~powershell
.\sensor-node-console.exe --version
.\ws302-reader.exe --version
.\ws302-reader.exe monitor --demo --samples 2 --interval 0.01 --json
~~~

可用 [SHA-256](../验证/Windows_SHA256.csv) 核对文件。保留[随附许可文本](../许可证)。
