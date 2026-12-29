# USB-C 全速信号

v2.8 沿用 PM2 基线板的 USB 走线。按两个插入方向分别求从 U26 到 USB2 的实际路径，[8 个焊盘](inputs/verified_pins.csv)与 PCB 及原理图网表一致。每版运行 72 个 ngspice 瞬态工况。两版的[路径](inputs/usb.csv)、[接地铜投影](inputs/projection.csv)、[截面扫描](inputs/impedance.csv)和[瞬态表](results/usb.csv)逐字节一致。[PM2 基线记录](PM2/results/usb.csv)单独保存，两版共用 [72 份网表](decks)。

| 经过点 | D+ | D− | 每线换层 |
|---|---:|---:|---:|
| U26.33 / .32 到 A6 / A7 | 59.514 mm | 59.514 mm | 2 次 |
| U26.33 / .32 到 B6 / B7 | 55.581 mm | 55.581 mm | 2 次 |

总线长还包含未插入一侧的分支。表中是单一插入方向的线段长度。按 CAD 坐标统计，同向对内差小于 0.001 mm。几何结果不代表制造精度。最长并行段在 L6，长度 30.10 mm，线宽 6 mil，边距 5.984 mil。参考面为 L5。L1 参考 L2。D− 在 L6 上另有 0.093 mm 投影经过非本线过孔的地铜开口。六个信号过孔各自最近的地孔中心距为 0.85～1.66 mm，见[坐标](inputs/via_distance.csv)。

![实际平面投影](inputs/projection.png)

## 截面与边沿

- 按板内介质厚度 3.913 mil、相对介电常数 4.1、侧地距离中位数 6.1 mil，以二维准静态奇模求解。假设成品铜厚 1.6 mil、侧蚀 0.7 mil、阻焊 1.2 / 0.6 mil，结果为 **86.18 Ω**、5.74 ps/mm。两档网格在 6 mil 侧地时给出 85.85 / 86.29 Ω。90 Ω ±10% 是本板设计筛查带。制板前向板厂确认成品铜、阻焊与实际叠层，要求阻抗条实测。
- [STM32U073 数据手册](https://www.st.com/resource/en/datasheet/stm32u073c8.pdf#page=109)给出的收发器输出阻抗为 28～44 Ω，内部有上拉，D+ 和 D− 无需另加端接串阻。模型取驱动 28 / 36 / 44 Ω、D+ 等效 1.5 kΩ、10% 到 90% 边沿 4 / 12 ns、线缆 1 / 5 m。U4、U30 为 [TECH PUBLIC ESD5311N](https://www.lcsc.com/product-detail/C2936982.html)，典型 0.3 pF，另扫 1、5 pF 作为附加电容压力。支线折合电容，传输线逐腿取奇模阻抗，线缆每腿 45 Ω、5 ns/m。
- 12 Mbit/s 下，72 组首次差分上升窗口都只有一次过零。以每次过零为起点，位周期 40%～60% 内的最小正向差分为 3.130 V，最小负向幅度 3.035 V。全组主机端 D+ 最高 4.088 V、最低 −0.921 V。模型采用无损线、线性源和高阻接收端，未包含主机输入钳位。这两个峰值是压力提示，不能据此判定引脚安全性。未跑完整 USB 帧、抖动、眼图模板或主机反向发送。
- 样机按两种插向和最长实际线缆测 U26 端及连接器端波形，核实过冲、交越、枚举与连续传输。确认实测驱动和线缆后再考虑改变阻抗。可参考 [ST AN4879](https://www.st.com/resource/en/application_note/an4879-usb-hardware-design-guidelines-for-stm32-microcontrollers-stmicroelectronics.pdf)。

## 复算

在 `硬件/SI/USB` 运行。使用 Python 3.11、NumPy、SciPy、Shapely 2、Matplotlib 和 ngspice 46。第一条命令从 [KA_v2.8.epro2](../../KA_v2.8.epro2) 提取数据，第二条运行仿真。把 DLL 路径换成本机路径。脚本会覆盖 inputs、results、decks 中的同名文件。比较旧板时请用独立目录存放脚本和结果。

```powershell
python -B -X utf8 extract.py "../../KA_v2.8.epro2"
python -B -X utf8 simulate.py "D:/Kicad_10/bin/ngspice.dll"
```

[截面数据](results/usb_effective.csv)　[仿真日志](results/ngspice.log)　[一组 5 m 线缆波形数据](results/usb_A_5m_36R_4ns_0.3p.csv.gz)
