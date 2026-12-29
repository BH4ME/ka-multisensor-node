# KA v2.8 节点控制台和风速计工具

从 [Release 完整包](https://github.com/BH4ME/ka-multisensor-node/releases/download/v2.8/KA_v2.8.zip)解压运行，具体文件见 [Windows 程序说明](../Windows/README.md)。ChirpStack 的默认主机是 localhost。整板通过主控的 USB CDC 口连接。风速计单测用 USB 转 RS485 适配器，默认 9600、8E1、站号 1。

## 在源码目录运行

以下命令在 Windows PowerShell 中执行。实测环境为 Python 3.11.4、Tcl/Tk 8.6.12、pyserial 3.5。先安装带 Tcl/Tk 的 Python，随包已备好 pyserial 安装文件。

~~~powershell
python -m venv .venv
$py = ".\.venv\Scripts\python.exe"
& $py -m pip install --no-index --find-links ..\离线依赖 -r requirements.txt
& $py -B scripts\sensor_node_console_cli.py --version
& $py -B scripts\ws302_reader_cli.py --version
& $py -B scripts\ws302_reader_cli.py monitor --demo --samples 2 --interval 0.01 --json
~~~

两条版本命令应分别显示 sensor-node-console v2.8 和 ws302-reader v2.8。最后一条命令打印两行模拟风速记录。要启动窗口，执行以下任一条命令。

~~~powershell
& $py -B scripts\sensor_node_console_gui.py
& $py -B scripts\ws302_reader_gui.py
~~~

连接整板时选择 Serial USB，刷新端口，确认波特率 115200，再点 Connect。握手先读配置再读状态，连接时不会自动校时或修改配置。连接 v2.8 固件后，Node status 面板的 Firmware 应为 2.8.0。

Start monitor 会主动触发采样。校时需单独点 Set PC time。Apply now 更改运行参数，Save configuration 将参数存入设备。控制台还不能读取三路电源的 0x0C 消息。

## 本机自检

~~~powershell
& $py -B -X utf8 -m unittest discover -s tests -v
& $py -B -X utf8 ..\验证\test_widgets.py
& $py -B -X utf8 ..\验证\compare_v4.py
& $py -B -X utf8 scripts\check_peripheral_links.py
node chirpstack\payload_codec.test.js
~~~

- [126 项测试](../验证/单元测试.txt)覆盖本包保留的上位机测试。窗口检查模拟空端口，隐藏窗口后读取控件，并执行 Demo 单次采样。
- [协议对照](../验证/compare_v4.txt)用 64 位 MinGW GCC 临时编译随包固件的协议代码，要求 gcc.exe 在 PATH 或安装于 C:\msys64\ucrt64\bin。0x01～0x0B 各测明文和加密，并比较默认配置。命令行格式化会省略部分错误名，排故时还需核对 error_flags 原始位。
- 外设检查扫描此包的两个 CMake 目标和 15 项既有外设代码引用，不覆盖新增电流监测。最后一条是独立的 LoRaWAN 编解码对照，实测使用 Node.js 24.15.0。
- 以上命令不连接实际设备。另有 scripts\usb_cdc_acceptance_report.py 会通过 ST-LINK 复位主控，实板运行前先确认允许中断采集，并确认随包 ELF 与所测固件匹配。

## Windows 可执行文件

本包四个程序用 PyInstaller 6.22.1 生成。重新打包还需要安装 PyInstaller 和它的依赖，离线目录仅含运行时所需的 pyserial。先保存 dist 和 build 目录下已有的自定义构建产物，打包脚本会替换它管理的输出。

~~~powershell
& $py -m pip install pyinstaller==6.22.1
& $py -B scripts\build_release.py
~~~

输出在 `dist\ws302-reader-v2.8-windows`。四个程序的产品版本统一为 v2.8，Windows 数值版本为 2.8.0.0。可在[版本核对记录](../验证/版本核对.txt)里查看文件属性、命令行输出和窗口标题。分发程序时请保留[第三方许可](../许可证)和[文件校验值](../验证/Windows_SHA256.csv)。
