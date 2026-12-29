"""比较 PM2 和 v2.8 的导出结果。只读取 CSV，不重新仿真。"""
from pathlib import Path
import csv
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib import font_manager

here=Path(__file__).resolve().parent
plt.rcParams["font.family"]=["Microsoft YaHei","DejaVu Sans"]
plt.rcParams['axes.unicode_minus']=False
plt.rcParams['font.size']=10
def read(file):
    with (here/file).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))
def draw(ax,file,x,y,label,color,scale=1):
    data=read(file)
    ax.plot([float(r[x])/scale for r in data],[float(r[y]) for r in data],color=color,lw=1.5,label=label)
fig,canvas=plt.subplots(2,2,figsize=(11,6.8),layout='constrained')
for tag,colour in [('PM2','#697689'),('v2.8','#007660')]:
    draw(canvas[0,0],f'tran/{tag}_stress_gas.csv','us','v(u14)',tag,colour)
    draw(canvas[0,1],f'tran/{tag}_stress_wind.csv','us','v(u6)',tag,colour)
    draw(canvas[1,0],f'ac/{tag}_stress_lora.csv','Hz','ohm',tag,colour,1e6)
draw(canvas[1,1],'sag/v2.8_450mV_40us.csv','us','v(tap5)','TP5','#667792')
draw(canvas[1,1],'sag/v2.8_450mV_40us.csv','us','v(u8)','U8','#007660')
canvas[1,1].axhline(4.5,ls='--',lw=1,color='#b84425',label='4.5 V')
canvas[1,1].set_xlim(15,90)
canvas[0,0].set_xlim(19.8,29)
canvas[0,1].set_xlim(19.8,25)
for i,ax in enumerate(canvas.flat):
    ax.set_title(['U14 端增加 185 mA','U6 发送电流从 2 mA 升至 60 mA','U1 供电端的交流阻抗','v2.8 在 U53 输出跌落 450 mV 时的响应'][i],loc='left',fontsize=12)
    ax.set_xlabel('频率 / MHz' if i==2 else '时间 / µs')
    ax.set_ylabel('阻抗 / Ω' if i==2 else '电压 / V')
    if i==2:
        ax.set_xscale('log')
        ax.set_yscale('log')
        ax.set_xlim(.001,10)
    ax.grid(color='#d9dde2',lw=.5)
    ax.spines[['top','right']].set_visible(False)
    ax.legend(frameon=False,fontsize=9)
fig.savefig(here/'PI.png',dpi=170)
