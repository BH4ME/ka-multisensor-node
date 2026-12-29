# SPI、I²C、串口与风速仪线缆

**保留四只 33 Ω 串阻。风速仪在干线末端时，确认仪表端有且只有一只 120 Ω 终端。** 两路 I²C 维持 2.7 kΩ 上拉，SPS30 和差压分时接通。外接排线较长时，先在线束末端测 SCL、SDA 上升时间。

![四个接收端的电压波形](波形.png)

分别从 [PM2](PM2/inputs/board.json) 和 [v2.8](v2.8/inputs/board.json) 原生板提取铜线。选取的 [103](PM2/inputs/verified_pads.csv) 和 [111](v2.8/inputs/verified_pads.csv) 个焊盘均与同版 PCB 网表及原理图逐项一致。每版均运行 ngspice 46 瞬态 352 组，含 96 组 SPI、80 组 I²C、8 组电量计应答、114 组 UART 及 54 组 RS-485。PM2 基线保留原固件的提取记录。v2.8 从随附固件重取时钟和接口设置，SPI 分频、I²C 时序寄存器及串口波特率与基线一致。部分工况用于找边界，实物驱动强度、线束、铜厚及回流路径仍会影响峰值。

## SPI1　先量闪存第 6 脚

[固件](v2.8/inputs/firmware_lines.json)设置 HSI 16 MHz、四分频、模式 0，半个周期 125 ns。CLK、MOSI、片选由 U26 驱动，MISO 由 U29 驱动。串阻分布如下。

| 信号 | 发射端 | 串阻 | 接收端 |
|---|---|---|---|
| SCK | U26.15 | R246 | U29.6 |
| MOSI | U26.17 | R247 | U29.5 |
| MISO | U29.2 | R249 | U26.16 |
| 片选 | U26.14 | R248 | U29.1 |

在 18 Ω 源阻、0.6 ns 快边沿下，SCK 接收峰值由 4.665 V 降到 3.316 V，8 ns 时由 3.396 V 降到 3.302 V。四路采用板上阻值时，所扫条件下上升后均未向下回穿 2.31 V。电压进入 3.3 V ±10% 的最长时间约 29.2 ns。[逐线长度与峰值](SPI对照.csv) · [全部工况](v2.8/results/spi.csv)

源阻扫 18、40 Ω，边沿按 10% 至 90% 的 0.6、2、8、25 ns 估算。0.6 ns 用于观察快速跳变，实际 GPIO 配置为低速。[STM32U073 表 66](https://www.st.com/resource/en/datasheet/stm32u073cb.pdf#page=85) 在 2.7–3.6 V、50 pF 时给出 5 MHz 和 25 ns 上限。按 [MX25R6435F 第 64 页](https://www.macronix.com/Lists/Datasheet/Attachments/8868/MX25R6435F%2C%2520Wide%2520Range%2C%252064Mb%2C%2520v1.6.pdf#page=64) 取闪存端 6 pF，主控端估 5 pF，另加焊盘 1.5 pF 和过孔电容。串阻前短线用 π 型 LC，后段按实际长度用传输线。片选支线折入总长。未建引脚钳位、互耦和闪存内部时延。上板用低电容探头，在接收端核对峰值、时钟与数据相对时序，并做读回校验。

## I²C　线束电容要按每根线计算

两路时序寄存器都是 0x30511315。按 [RM0503](https://www.st.com/resource/en/reference_manual/DM00908031.pdf#page=1010) 换算的高、低计数为 5.0、5.5 µs，SCLDEL 和 SDADEL 为 1.50、0.25 µs。计数未含引脚和同步延迟。[标准模式](https://www.nxp.com/docs/en/user-guide/UM10204.pdf#page=44) 按高低时间至少 4.0、4.7 µs，上升和下降不超过 1000、300 ns，总电容不超过 400 pF 筛查。SCLDEL 按上升时间加 250 ns 复核。

| 接法 | 板与器件负载，SCL/SDA 取大值 | 未加线束最慢上升 | 另加 300 pF 时 SCL 上升 |
|---|---:|---:|---:|
| I²C1，含 FPC2 插座 | 79.62 pF | 184 ns | 877 ns |
| I²C2，接 SPS30 | 63.08 pF | 146 ns | 836 ns |
| I²C2，接 SDP33 | 72.14 pF | 167 ns | 未外加 |
| I²C2，两路强制同时接入 | 99.01 pF | 229 ns | 919 ns |

[上拉取标称和 +1%](v2.8/results/i2c.csv)，表中列较慢者。FPC2、SPS30 另加 350 pF 后，SCL 上升时间仍可能小于 1 µs，但总电容已超过 400 pF。两路同时接入另加 300 pF 时，最重一根线仅剩约 1 pF。按 [SPS30 第 4 页](https://sensirion.com/media/documents/8600FF88/64A3B8D6/Sensirion_PM_Sensors_Datasheet_SPS30.pdf#page=4) 的建议，超过 20 cm 优先考虑 UART，现板需同步改接口及固件。外接模块不得把主干拉到 5 V。

I²C1 主干按器件和焊盘 28 pF 加 [U61 的 3 pF](https://www.ti.com/lit/ds/symlink/ina3221.pdf#page=5)，U11 端加 12 pF。R6/R7 均 150 Ω。以 [MAX17205 的低电平测试条件](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX17201-MAX17215.pdf#page=15) 作 100 Ω 和固定 0.4 V 两个近似，主干低电平分别 0.280、0.553 V，外加 4.7 kΩ 上拉后为 0.420、0.633 V。测量时同时看 U11.12、U22.15 与 U26.43。[ACK 记录](v2.8/results/ack.csv)

I²C2 主干、SPS30、SDP33 分别另估 8、12、15 pF。[U12 TMUX1112](https://www.ti.com/lit/ds/symlink/tmux1112.pdf#page=8) 在 3.3 V 下按导通 3.7 Ω、全通道 17 pF、关断源端 7 pF 计算。主控低电平驱动估 30 Ω。负载和漏电需实测，脚本未覆盖全部从机的时钟拉伸和起止条件。

## RS-485　分别核对两端终端

R18、R20 每线保留 10 Ω。U6 高阻时，从 CN1 看入原板，R19 与两只串阻组成约 140 Ω，低频反射系数为 +7.69%。v2.8 将 R19 接在端口侧，名义值为 120 Ω，低频电阻匹配。TVS 和走线电容仍会反射高频分量。

| 100 m 双绞线，每线 TVS 估 1 nF | PM2 | v2.8 |
|---|---:|---:|
| 两端终接，主板发送，远端稳态 | 1.580 V | 1.483 V |
| 两端终接，主板接收，U6 稳态 | 1.580 V | 1.768 V |
| 主板发送，远端高阻，远端峰值 | 4.198 V | 约 4.08 V |

端接外移后，本板接收幅度增大，远端接收幅度略降。表中 1.483 V 是线末差分电压，发送器管脚的 54 Ω 额定测试条件另行核对。若主板处在总线中部，R19 不装。先查风速仪有无内置终端，再用最长线束测末位、方向切换和首个应答。

按 [THVD1450 第 11 页](https://www.ti.com/lit/ds/symlink/thvd1450.pdf#page=11) 取典型 3 ns 边沿。模型假设差分源 ±3.3 V、40 Ω，双绞线 120 Ω、5 ns/m，回路电阻 0.18 Ω/m 均分两端。D5、D6 电容各扫 0.2、1、3 nF，未计共模、浪涌和多节点。模拟长度 1、10、100 m，不能据此保证最远通信距离。[发送与接收记录](v2.8/results/rs485.csv)

## UART　测接收脚和方向控制

USART1 调试点和 USART2 无线模组为 115200 bit/s。USART3 经 U9 接 U6，9600 bit/s、8E1。UART4 经 U15 选择四个气体口，9600 bit/s、8N1。供货资料《1气体传感器模组规格书(1).doc》列出 3.3 V UART。换模块时仍要实测 TX 电平。

[114 组边沿](v2.8/results/uart.csv)的首次到达 2.31 V 最慢约 51.1 ns，均无回穿。驱动取 30 Ω，边沿 2、8、25 ns，输入负载 7 pF，方向控制 10 pF 并保留 R212 下拉。气体线束另加 0 或 100 pF。[U9](https://www.ti.com/lit/ds/symlink/tmux1511.pdf#page=7) 取 2 Ω、3.3 pF，[U15](https://www.ti.com/lit/ds/symlink/sn74lv4052a.pdf#page=5) 取 30 或 190 Ω、17 pF。这里只检查开关接通后的电压边沿，需另测 DE 释放、通道切换、掉电反灌及协议误码。

## 复算

在 `硬件/SI/总线` 运行。使用 Python 3.11、NumPy、Matplotlib 和 ngspice 46。把命令中的 DLL 路径换成本机路径。日志中有找不到 `spinit` 的提示，这些网表只用 ngspice 内置元件。

如需从 [KA_v2.8.epro2](../../KA_v2.8.epro2) 和[固件](../../../固件/)重新提取，另装 SciPy、Shapely 2，先执行下面两条命令。第二条同时核对工程 SHA-256 和 111 个焊盘的网络。沿用现有输入时可跳过。

```powershell
python -B -X utf8 extract.py "../../KA_v2.8.epro2" "../../../固件" v2.8
python -B -X utf8 check_pads.py ../.. v2.8
```

运行两版的瞬态仿真，再生成对照表和波形图。脚本会覆盖各目录下的同名输出。

```powershell
python -B -X utf8 simulate.py PM2 "D:/Kicad_10/bin/ngspice.dll"
python -B -X utf8 simulate.py v2.8 "D:/Kicad_10/bin/ngspice.dll"
python -B -X utf8 compare.py --draw
```

提取脚本读取原生 LINE、VIA、PAD_NET、LAYER_PHYS 和重铺后的 POURED。L1、L6 线以 L2、L5 地为参考，按孤立微带二维准静态截面估算，外铜 1.6 mil、侧蚀 0.7 mil、阻焊厚 1.2/0.6 mil、介电常数 3.8。L4 慢线以 L3 邻近铜面作均匀介质近似，投影表仅显示到 L5 地的几何覆盖。通孔估 0.4 pF、6.8 ps/mm。没有执行耦合场或全板三维求解。

[PM2 线长](PM2/inputs/nets.csv) · [v2.8 线长](v2.8/inputs/nets.csv) · [v2.8 参考地开口](v2.8/inputs/openings.csv) · [PM2 日志](PM2/results/ngspice.log) · [v2.8 日志](v2.8/results/ngspice.log)。两版的 decks 目录保留逐例网表，results 中的 csv.gz 保存代表波形，每三点留一点。统计读取全部采样点。
