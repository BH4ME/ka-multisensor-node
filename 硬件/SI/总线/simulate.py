"""从各版实际铜数据构造传输线与集中参数模型，调用 ngspice 共享库。"""
from pathlib import Path
from itertools import product
import csv, json, sys, re
import numpy as np
from ng import Ngspice

ROOT = Path(__file__).resolve().parent
BASE = ROOT/sys.argv[1]
OUT = BASE/'results'
DECK = BASE/'decks'
OUT.mkdir(exist_ok=True)
DECK.mkdir(exist_ok=True)
BOARD = json.loads((BASE/'inputs/board.json').read_text(encoding='utf8'))
PARTS = BOARD['parts']
RATE = BOARD['rates']
with (BASE/'inputs/nets.csv').open(encoding='utf-8-sig') as f:
    NET = {r['net']:r for r in csv.DictReader(f)}
DLL = Path(sys.argv[2] if len(sys.argv)>2 else 'D:/Kicad_10/bin/ngspice.dll').resolve()
SPICE = Ngspice(DLL)
SPICE.api.ngSpice_Command(b'version')
LOG = [BOARD['sha256'],'\n'.join(SPICE.output)]
COUNT = 0


def save(name, rows):
    with (OUT/(name+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:
        writer = csv.DictWriter(f,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    print(name,len(rows),flush=True)
    (OUT/'ngspice.log').write_text('\n'.join(LOG),encoding='utf8')


def ohm(ref):
    s = PARTS[ref]['value'].replace('Ω','').replace('R','').replace(' ','')
    return float(s[:-1])*1000 if s.endswith('k') else float(s)


def pin(r,k):
    return PARTS[r]['pins'][str(k)]


def cap(n):
    return float(NET[n]['cap_pF'])


def tline(label, n, start, end):
    row = NET[n]
    return f"T{label} {start} 0 {end} 0 z0={row['z0_ohm']} td={row['delay_ps']}p\n"


def run(key, deck, step, stop, nodes, keep=False):
    global COUNT
    deck = key+' '+BASE.name+'\n'+deck.strip()+'\n.save time '+' '.join('v('+n+')' for n in nodes)
    deck += f'\n.options reltol=.0001 method=trap\n.tran {step}n {stop}n 0 {step}n\n.end\n'
    (DECK/(key+'.cir')).write_text(deck,encoding='ascii')
    a,log = SPICE.solve(deck,nodes)
    LOG.append(key+'\n'+log)
    data = np.array(a)
    data[0]*=1e9
    assert np.all(np.isfinite(data)) and data[0,-1]>=stop-.001,key
    if keep:
        np.savetxt(OUT/(key+'.csv.gz'),data.T[::3],delimiter=',',comments='',fmt='%.8g',
                   header='time_ns,'+','.join(n+'_V' for n in nodes))
    COUNT+=1
    return data


def cross(t,x,level):
    ix=np.flatnonzero((x[1:]>=level)&(x[:-1]<level))
    if not len(ix):
        raise ValueError('未越过门限 '+str(level))
    i=ix[0]
    return t[i]+(level-x[i])*(t[i+1]-t[i])/(x[i+1]-x[i])


def spi():
    rows=[]
    half=5e8/RATE['spi_Hz']
    for sig,mc,flash in [('SCK',15,6),('MOSI',17,5),('MISO',16,2),('NS',14,1)]:
        a,b = pin('U26',mc),pin('U29',flash)
        if sig=='MISO': a,b=b,a
        series=''
        if a!=b:
            series,=[r for r,p in PARTS.items() if r.startswith('R') and set(p['pins'].values())=={a,b}]
        fitted=ohm(series) if series else 0
        # 串阻前后分别取各段实际线长和阻抗。片选支线并入该网总长。
        load=(5 if sig=='MISO' else 6)+1.5+.4*int(NET[b]['vias'])
        pull='Vcc sup 0 3.3\nR24 sup rx 10000\n' if sig=='NS' else ''
        for driver,rs,tr in product([18,40],sorted({0,22,33,fitted}),[.6,2,8,25]):
            key=f'spi_{sig}_{driver}R_{int(rs)}add_{int(tr*10)}d'
            source = f'Rdrv src tx {driver+rs}\n'
            if series:
                # 串阻前 1~12 mm 短线用 π 型 LC，避免两个无损延迟的重复断点。
                c=cap(a)/2
                ln=float(NET[a]['delay_ps'])*float(NET[a]['z0_ohm'])/1000
                source = f'Rdrv src drv {driver}\nCa drv 0 {c}p\nLb drv pre {ln}n\nCb pre 0 {c}p\n'
                source += f'Rs pre tx {max(.01,rs)}\n'
            deck = f'Vdrv src 0 PULSE(0 3.3 2n {tr*1.25}n {tr*1.25}n {half-tr*1.25}n {2*half}n)\n'
            deck+=source+tline('line',b,'tx','rx')+pull+f'Cinput rx 0 {load}p\nRi rx 0 10meg'
            step=.02
            t,rx,tx=run(key,deck,step,half+55,['rx','tx'],sig=='SCK' and driver==18 and rs in (0,33) and tr in (.6,8))
            mask=t<half+2
            bad=t[mask & (abs(rx-3.3)>.33)]
            rows.append(dict(case=key,signal=sig,driver_ohm=driver,series_ohm=rs,edge_ns=tr,
                fitted_ref=series,as_built=int(rs==fitted),source_mm=float(NET[a]['mm']) if series else 0,
                far_mm=NET[b]['mm'],flight_ps=NET[b]['delay_ps'],load_pF=load,
                peak_V=rx.max(),min_V=rx.min(),rise70_ns=cross(t,rx,2.31)-2,
                settled10_ns=bad[-1]-2,halfclock_ns=half,
                recross70=int(np.sum((rx[:-1]>=2.31)&(rx[1:]<2.31)&mask[1:]))))
    save('spi',rows)


def timing(bus):
    reg=int(RATE['i2c'+str(bus)],16)
    tick=((reg>>28)+1)*1e9/RATE['hsi_Hz']
    return dict(bus=bus,reg=hex(reg),high_ns=(((reg>>8)&255)+1)*tick,
                low_ns=((reg&255)+1)*tick,setup_ns=(((reg>>20)&15)+1)*tick,
                hold_ns=((reg>>16)&15)*tick)


def i2c():
    assert PARTS['U12']['value'].startswith('TMUX1112')
    assert pin('U12',3)==pin('U12',11)=='I2C2_SCL'
    assert pin('U12',14)==pin('U12',6)=='I2C2_SDA'
    assert pin('U61',6)=='I2C1_SCL' and pin('U61',7)=='I2C1_SDA'
    save('timing',[timing(1),timing(2)])
    rows=[]
    for bus,leg in product((1,2),('SCL','SDA')):
        sig=f'I2C{bus}_{leg}'
        pull,=[r for r in ('R25','R27','R28','R29') if pin(r,1)==sig]
        times=timing(bus)
        for mode in (['fpc'] if bus==1 else ['off','sps','sdp','both']):
            for extra in ([0,20,100,300,350,400] if mode in ('fpc','sps','both') else [0]):
                for percent in (100,101):
                    key=f'i2c{bus}_{leg}_{mode}_{extra}p_{percent}'
                    rp=ohm(pull)*percent/100
                    nodes=['x']
                    network=''
                    if bus==1:
                        # INA3221 另计 3 pF。U11 在串阻后单独建模。
                        main=cap(sig)+28+3+extra
                        ref='R7' if leg=='SCL' else 'R6'
                        assert pin(ref,2)==sig
                        branch=cap(pin(ref,1))+12
                        network=f'Rgauge x gauge {ohm(ref)}\nCgauge gauge 0 {branch}p\n'
                        nodes+=['gauge']
                        total=main+branch
                    else:
                        main=cap(sig)+8
                        branches=0
                        for j,enabled,load in [(2,mode in ('sps','both'),12+extra),
                                               (3,mode in ('sdp','both'),15)]:
                            # S 侧接主干，断开为 7 pF。导通时将整通道 17 pF 对半分配。
                            main+=8.5 if enabled else 7
                            if enabled:
                                c=cap(sig+'_OUT_SENSOR_'+str(j))+load+8.5
                                branches+=c
                                nodes.append('b'+str(j))
                                network+=f'Rsw{j} x b{j} 3.7\nCsw{j} b{j} 0 {c}p\n'
                        total=main+branches
                    high=times['high_ns']
                    low=times['low_ns']
                    deck=f"""Vcc supply 0 3.3
Rpull supply x {rp}
Cmain x 0 {main}p
{network}Vgate gate 0 PULSE(3.3 0 100n 1n 1n {high}n {high+low}n)
Sdrive x 0 gate 0 low
.model low SW(Ron=30 Roff=1e12 Vt=1.65 Vh=.01)"""
                    data=run(key,deck,2,high+900,nodes,leg=='SCL' and mode in ('sps','fpc') and extra in (20,300,400) and percent==101)
                    t=data[0]
                    tr=tf=0
                    for y in data[1:]:
                        tr=max(tr,cross(t,y,2.31)-cross(t,y,.99))
                        tf=max(tf,cross(t,-y,-.99)-cross(t,-y,-2.31))
                    rows.append(dict(case=key,bus=bus,pin=leg,mode=mode,pull_ohm=rp,extra_pF=extra,
                        total_pF=total,rise_ns=tr,fall_ns=tf,setup_margin_ns=times['setup_ns']-tr-250,
                        within_400pF=int(total<=400),edges_ok=int(tr<=1000 and tf<=300),
                        sm_screen=int(total<=400 and tr<=1000 and tf<=300 and times['setup_ns']>=tr+250
                                      and high>=4000 and low>=4700)))
    save('i2c',rows)


def ack():
    rows=[]
    for extra,rpar,model in product((20,300),(0,4700),('100ohm','400mV')):
        src,ron=(0,100) if model=='100ohm' else (.4,.01)
        rp=1/(1/ohm('R25')+(1/rpar if rpar else 0))
        key=f'ack_{extra}p_{rpar}R_{model}'
        deck=f"""Vcc supply 0 3.3
Rpull supply x {rp}
Cmain x 0 {cap('I2C1_SDA')+31+extra}p
R6 x gauge {ohm('R6')}
Cgauge gauge 0 {cap(pin('R6',1))+12}p
Vlow low 0 {src}
Vgate gate 0 PULSE(0 3.3 100n 1n 1n 5u 10u)
Sdrive gauge low gate 0 ack
.model ack SW(Ron={ron} Roff=1e12 Vt=1.65 Vh=.01)"""
        t,x,g=run(key,deck,1,2200,['x','gauge'])
        rows.append(dict(case=key,extra_pF=extra,extra_pull_ohm=rpar,sink_model=model,
                         main_V=x[-1],gauge_V=g[-1],sink_mA=1000*(3.3-x[-1])/rp,
                         fall_ns=cross(t,-x,-.99)-cross(t,-x,-2.31)))
    save('ack',rows)


def rs485():
    rows=[]
    chip={pin('U6',6),pin('U6',7)}
    connector={pin('CN1',2),pin('CN1',3)}
    r19=set(PARTS['R19']['pins'].values())
    assert r19 in (chip,connector)
    assert chip=={pin('D6',2),pin('D5',1)}
    assert {pin('R18',2),pin('R20',2)}==chip and {pin('R18',1),pin('R20',1)}==connector
    series=ohm('R18')+ohm('R20')
    r=ohm('R19')
    ca=sum(cap(n) for n in chip)/4
    cb=sum(cap(n) for n in connector)/4
    period=1e9/RATE['uart3']
    for meters,far,c,side,dirn in product([1,10,100],[120,1000000],[200,1000,3000],['chip','cn'],['tx','rx']):
        if dirn=='rx' and far!=120: continue
        key=f'rs_{dirn}_{side}_{meters}m_{far}R_{c}p'
        drive,watch=('chip','far') if dirn=='tx' else ('far','chip')
        deck=f"""Vdrv src 0 PULSE(-3.3 3.3 20n 3.75n 3.75n {period}n {period*2}n)
Rdrv src {drive} 40
R19 {side} 0 {r}
Ctvs chip 0 {ca+c/2}p
Rseries chip cn {series}
Ccn cn 0 {cb}p
Rloss1 cn start {meters*.09}
Tline start 0 end 0 z0=120 td={meters*5}n
Rloss2 end far {meters*.09}
Rremote far 0 {far}
Cremote far 0 15p"""
        t,y=run(key,deck,.65,10900,[watch],meters==100 and c==1000)
        # 以导纳矩阵独立核对传输线达到直流时的接收电压。
        a,b=1/series,1/(meters*.18)
        mat=np.array([[a,-a,0],[-a,a+b,-b],[0,-b,b+1/far]])
        i=0 if side=='chip' else 1
        mat[i,i]+=1/r
        i=0 if dirn=='tx' else 2
        mat[i,i]+=1/40
        source=np.zeros(3)
        source[i]=3.3/40
        dc=np.linalg.solve(mat,source)[2-i]
        assert abs(y[-1]-dc)<.015,(key,y[-1],dc)
        load=r+(series if side=='chip' else 0)
        rows.append(dict(case=key,dir=dirn,as_built=int((side=='chip')==(r19==chip)),R19_at=side,
                         cable_m=meters,far_ohm=far,tvs_each_pF=c,local_rx_ohm=load,
                         gamma=(load-120)/(load+120),first_200mV_ns=cross(t,y,.2)-20,peak_V=y.max(),
                         at_10p9us_V=y[-1],dc_V=dc,recross_200mV=int(np.sum((y[1:]<.2)&(y[:-1]>=.2)))))
    save('rs485',rows)


def uart():
    assert PARTS['U9']['value'].startswith('TMUX1511')
    assert PARTS['U15']['value'].startswith('SN74LV4052A')
    assert pin('U1',1)=='USART2_TX' and pin('U1',2)=='USART2_RX'
    rows=[]
    paths=[(1,'TX','USART1_TX',''),(2,'TX','USART2_TX',''),(2,'RX','USART2_RX',''),
           (3,'TX','USART3_TX','USART3_TX_OUT'),(3,'RX','USART3_RX_OUT','USART3_RX'),
           (3,'DE','USART3_RTS_DE','USART3_RTS_DE_OUT')]
    for sensor in ['CO','SO2','NO2','EXTRA']:
        paths.extend([(4,sensor+'_TX','USART4_TX',sensor+'_RX'),
                      (4,sensor+'_RX',sensor+'_TX','USART4_RX')])
    for port,label,first,last in paths:
        baud=RATE['uart'+str(port)]
        unit=1e9/baud
        loads=[0,100] if port==4 else [0]
        switches={1:[0],2:[0],3:[2],4:[30,190]}[port]
        for load,sw,tr in product(loads,switches,[2,8,25]):
            key=f'uart{port}_{label}_{load}p_{sw}R_{tr}ns'
            # 前 160 ns 的单边沿，后续变位用实际波特率。
            deck=f'Vsrc src 0 PULSE(0 3.3 5n {1.25*tr}n {1.25*tr}n {unit-1.25*tr}n {2*unit}n)\nRsrc src tx 30\n'
            if port==1:
                # 2.1 mm 调试点单程仅约 13 ps，采用集中电容。
                deck=deck.replace('Rsrc src tx 30','Rsrc src rx 30')+f'Ctp rx 0 {cap(first)}p\n'
            elif not last:
                deck+=tline('1',first,'tx','rx')
            else:
                c=(3.3 if port==3 else 17)/2
                deck+=tline('1',first,'tx','sa')+tline('2',last,'sb','rx')
                deck+=f'Csa sa 0 {c}p\nRsw sa sb {sw}\nCsb sb 0 {c}p\n'
            if label=='DE':
                deck+=f"Rpdown rx 0 {ohm('R212')}\n"
            cin=10 if label=='DE' else 7
            # 模组在线束远端，模组发出的信号把附加电容放到驱动一侧。
            if port==4 and label.endswith('RX') and load:
                deck+=f'Cleads tx 0 {load}p\n'
            else:
                cin+=load
            deck+=f'Cin rx 0 {cin}p\nRleak rx 0 10meg'
            t,v=run(key,deck,.04,160,['rx'],(port==2 and label=='TX' or label=='NO2_TX') and tr==8)
            high=cross(t,v,2.31)-5
            rows.append(dict(case=key,port=port,path=label,baud=baud,first_net=first,second_net=last,
                load_pF=load,switch_ohm=sw,edge_ns=tr,rise70_ns=high,
                bit_used_pct=100*high/unit,peak_V=v.max(),final_V=v[-1],
                recross70=int(np.sum((v[:-1]>=2.31)&(v[1:]<2.31)))))
    save('uart',rows)


if __name__=='__main__':
    spi()
    i2c()
    ack()
    rs485()
    uart()
    print(COUNT,'cases')
