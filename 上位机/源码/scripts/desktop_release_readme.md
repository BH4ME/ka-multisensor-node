# KA 节点工具 v2.8

整板用 sensor-node-console-gui.exe，单独测风速计用 ws302-reader-gui.exe。
整板接主控的 USB CDC 口。风速计单测用 USB 转 RS485 适配器，默认 9600 8E1、站号 1。
这两个程序各自有命令行入口，在 PowerShell 中执行下列命令即可离线验证。

    .\sensor-node-console.exe --version
    .\ws302-reader.exe --version
    .\ws302-reader.exe monitor --demo --samples 2 --interval 0.01 --json

前两条命令分别输出 sensor-node-console v2.8 和 ws302-reader v2.8。最后一条命令生成两行模拟风速记录。三路电源的 0x0C 读数未集成在本程序中。
分发可执行文件时一并保留上级目录的许可证和版本信息。
