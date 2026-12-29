"""汇总两次独立提取和瞬态仿真。可选参数 --draw 生成示波图。"""
import csv
import json
import sys
from pathlib import Path
import numpy as np

base = Path(__file__).resolve().parent


def table(v, name):
    with (base/v/name).open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def select(rows, **terms):
    return [r for r in rows if all(r[k]==str(v) for k,v in terms.items())]


def draw():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','Noto Sans CJK SC','DejaVu Sans'],
                         'axes.unicode_minus': False, 'font.size': 10.5, 'axes.spines.top': False,
                         'axes.spines.right': False, 'axes.edgecolor': '#99a3ae'})
    fig,axes=plt.subplots(2,2,figsize=(11.2,6.7),layout='constrained')
    blue,orange='#076586','#c05823'

    def line(ax,v,name,start,xmax,tag,color,scale=1):
        f=base/v/'results'/(name+'.csv.gz')
        t,y=np.loadtxt(f,delimiter=',',skiprows=1,usecols=(0,1),unpack=True)
        ax.plot((t-start)/scale,y,label=tag,color=color,linewidth=1.65)
        ax.set_xlim(-.035*xmax,xmax)

    a,b,c,d=axes.flat
    a.set_title('SCK  /  U29.6，0.6 ns 压力边沿',loc='left')
    b.set_title('I²C1  /  FPC2 外接负载，SCL',loc='left')
    c.set_title('RS-485  /  100 m 线缆，远端接收',loc='left')
    d.set_title('RS-485  /  100 m 线缆，U6 接收',loc='left')
    line(a,'PM2','spi_SCK_18R_0add_6d',2,7,'PM2 直连',orange)
    line(a,'v2.8','spi_SCK_18R_33add_6d',2,7,'v2.8 串 33 Ω',blue)
    line(b,'v2.8','i2c1_SCL_fpc_300p_101',100,3,'外加 300 pF',blue,1000)
    line(b,'v2.8','i2c1_SCL_fpc_400p_101',100,3,'外加 400 pF',orange,1000)
    for y in (.99,2.31):
        b.axhline(y,linestyle=':',linewidth=.9,color='#465867')
    line(c,'v2.8','rs_tx_cn_100m_120R_1000p',20,4,'远端 120 Ω',blue,1000)
    line(c,'v2.8','rs_tx_cn_100m_1000000R_1000p',20,4,'远端高阻',orange,1000)
    line(d,'PM2','rs_rx_chip_100m_120R_1000p',20,3,'PM2 芯片侧端接',orange,1000)
    line(d,'v2.8','rs_rx_cn_100m_120R_1000p',20,3,'v2.8 端口侧端接',blue,1000)
    for ax in axes.flat:
        ax.grid(color='#e2e7ea',linewidth=.6)
        ax.set_ylabel('差分电压 / V' if ax in [c,d] else '电压 / V')
        ax.set_xlabel('时间 / ns' if ax is a else '时间 / µs')
        ax.legend(frameon=False,fontsize=9,loc='lower right',facecolor='white')
    fig.savefig(base/'波形.png',dpi=170)
    plt.close(fig)


def summary():
    result=[]
    for v in ('PM2','v2.8'):
        doc=json.loads((base/v/'inputs/board.json').read_text(encoding='utf8'))
        log=(base/v/'results/ngspice.log').read_text(encoding='utf8')
        assert log.startswith(doc['sha256']) and 'aborted' not in log.lower()
        assert 'error:' not in log.lower()
        rows={}
        for name,count in [('spi',96),('i2c',80),('ack',8),('rs485',54),('uart',114)]:
            rows[name]=table(v,'results/'+name+'.csv')
            assert len(rows[name])==count
            for r in rows[name]:
                assert (base/v/'decks'/(r['case']+'.cir')).exists() and r['case'] in log
        for signal in ('SCK','MOSI','MISO','NS'):
            cases=select(rows['spi'],signal=signal,as_built=1)
            r,=select(cases,edge_ns=.6,driver_ohm=18)
            best,=select(cases,edge_ns=8,driver_ohm=18)
            result.append([v,signal,r['fitted_ref'] or '直连',r['source_mm'],r['far_mm'],
                           round(float(r['peak_V']),4),round(float(r['min_V']),4),round(float(best['peak_V']),4),
                           round(max(float(q['settled10_ns']) for q in cases),3),sum(int(q['recross70']) for q in cases)])
        print(v,doc['sha256'],len(table(v,'inputs/lines.csv')),'lines',len(table(v,'inputs/pads.csv')),'pads')
        print('I2C by mode / max(pF),max(ns) with no external load')
        for mode in ('fpc','sps','sdp','both'):
            cases=select(rows['i2c'],mode=mode,extra_pF=0)
            print(mode,*(round(max(float(r[k]) for r in cases),2) for k in ['total_pF','rise_ns']))
        print('UART',max(float(q['rise70_ns']) for q in rows['uart']),sum(int(q['recross70']) for q in rows['uart']))
    with (base/'SPI对照.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f)
        writer.writerow('版本 线名 源端串阻 串阻前_mm 串阻后或直连_mm 0.6ns峰值_V 0.6ns低点_V 8ns峰值_V 最慢进入正负10%_ns 上升回穿数'.split())
        writer.writerows(result)


if __name__=='__main__':
    summary()
    if '--draw' in sys.argv:
        draw()
