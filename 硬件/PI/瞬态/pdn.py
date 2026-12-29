"""电池供电状态。转换器用小信号输出网络，分支逐点注入并计算阻抗。"""
from common import *
import numpy as np

def circuit(data,corner,excite,ac):
    # stress:低平台、偏低的有效容量、长回路和较大回路电阻
    worst=corner!='nom'
    k=.4 if worst else .7
    if corner=='bias': k=.2
    rc=1.2 if worst else 1.
    lc=1.35 if worst else .8
    bat=5.6 if worst else 6.4
    rs=.25 if worst else .12
    a=4.99 if worst else 5.02
    b=3.24 if worst else 3.3
    f=5.15 if worst else 5.265
    g=3.34 if worst else 3.4
    c5=.017 if worst else .009
    d5=.210 if worst else .135
    t3=.048 if worst else .020
    r3=.12 if worst else .08
    rise=1.0 if not worst else .1
    if corner=='slow':rise=10
    if corner=='fast':rise=.05
    if corner=='fine':rise=.1
    # 真实工作时各受控域互斥。off 仍保留对应直流变换器的输入电容。
    pm=ac or excite in ['gas','spread','dip','sps','overlap','sys']
    wind=ac or excite in ['wind','overlap']
    sdp=ac or excite in ['sdp','overlap']
    nodes=['sys','vin53','aon','lora','mcu']
    s=f"""Power integrity: {corner} {excite} / all voltages relative to local return
* battery + contacts + BMS + switch + PMIC battery path
Vbat bat 0 {bat}
Lbat bat sys 250n Rser={rs}
Ipmic sys 0 2m
.model path5 D(Ron={d5} Roff=1T Vfwd={c5})
.model path3 D(Ron={r3} Roff=1T Vfwd={t3})
.options plotwinsize=0 threads=1 measdgt=12 reltol=.0002
"""
    seen=set()
    def caps(node,ids):
        nonlocal s
        for i in ids:
            ref='C'+str(i)
            assert ref not in seen
            seen.add(ref)
            # SYS 10uF 与升降压 22uF 在低容量角另按 25%。
            effective=None
            if worst and data['caps'][ref][1]>=10 and node in ['sys','vin46','vin47','vin53','n46','n47','n53']:
                effective=data['caps'][ref][1]*.25
            s+=cap(data,ref,node,k,effective)
    def converter(u,vin,vnom,vref,ratio,buck=False):
        nonlocal s
        l=320 if buck else 700
        rh=.26 if buck else .34
        # 电流反射按 Vout/(Vin*0.90) 固定，输入到输出残余传递系数 0.02。
        s+=f"""E{u} e{u} 0 VALUE={{{vnom}+.02*(V({vin})-{vref})}}
Rdc{u} e{u} i{u} 10m
Lreg{u} i{u} j{u} {l}n
Rhf{u} i{u} j{u} {rh}
Vsense{u} j{u} n{u} 0
Fload{u} {vin} 0 Vsense{u} {ratio:.7g}
"""
    def bead(num,p,n):
        nonlocal s
        s+=f"""RdcB{num} {p} bf{num} 50m
Lbead{num} bf{num} {n} 400n
Rloss{num} bf{num} {n} 440
"""
    def pulse(key,node,base,top,on=True):
        nonlocal s
        if ac or not on:
            s+=f'I{key} {node} 0 {base}m\n'
        else:
            s+=f'I{key} {node} 0 PULSE({base}m {top}m 20u {rise}u {rise}u 80u 1m)\n'
    caps('sys',[35,53,54,55,56,57])
    for u,mm,group in [(46,32,[65,118,119]),(47,49,[52,127,128]),(53,41,[49,136,137])]:
        s+=wire(str(u)+'vin','sys','vin'+str(u),mm,80,rc,lc,2)
        caps('vin'+str(u),group)
    converter(46,'vin46',a,bat,a/bat/.9)
    caps('n46',[121,122,123,124])
    s+='D52 n46 aon path5\n'
    for num,mm,ubuck,incap,src in [(12,30,20,88,'aon'),(16,33,42,92,'aon')]:
        s+=wire(str(num)+'in',src,'f'+str(num),mm,60,rc,lc,2)
        bead(num,'f'+str(num),'vin'+str(ubuck))
        caps('vin'+str(ubuck),[incap])
    converter(20,'vin20',b,5,b/5/.9,True)
    caps('n20',[87])
    s+='D50 n20 logic path3\n'
    s+=wire('rak','logic','lora',55,35,rc,lc,2)
    s+=wire('aux','lora','aux',23,22,rc,lc,2)
    caps('aux',[13,28,29,30,32,33])
    if 'C156' in data['caps']:
        # v2.8 从 U1 走到 C85 分叉，再分至新增 C156。
        s+=wire('85com','lora','j85',.889,10,rc,lc)
        s+=wire('85','j85','p85',1.332103,17,rc,lc)
        s+=wire('156com','j85','j156',.254,10,rc,lc)
    else:
        s+=wire('85','lora','p85',2.527616,10,rc,lc)
    caps('p85',[85])
    for c,(net,val) in data['caps'].items():
        if net=='3.3_MCU_VSYS' and c not in seen:
            assert c=='C156'
            s+=wire('156','j156','p156',2.397408,18,rc,lc)
            caps('p156',[156])
    s+=wire('mcu','lora','l3in',26,26,rc,lc,2)
    bead(3,'l3in','mcu')
    caps('mcu',[4,5,6,7,36,62,67,68,69,70,71,72])
    s+=wire('um','mcu','monitor',71,12,rc,lc,2)
    caps('monitor',[16,145,146,147,149,154])
    tx=excite in ['lora','overlap','sys']
    pulse('rak','lora',5.22,120 if worst else 87,tx)
    pulse('flash','aux',.1,10,tx)
    pulse('mcu','mcu',4,16,tx)
    pulse('monitor','monitor',.05,1.5,True)
    if pm:
        nodes+=['tap5','u8','u14','u17','u19','u24']
        converter(53,'vin53',a,bat,a/bat/.9)
        caps('n53',[139,140,141,142])
        # 异常源电压跌落独立于其余负载，持续 40 us。
        dip=.2 if excite=='dip' else 0
        s+=f'Vdip n53 ab PWL(0 0 30u 0 32u {dip} 72u {dip} 74u 0)\n' if not ac else 'Vdip n53 ab 0\n'
        s+='D54 ab p5 path5\nLpath5 p5 m5 2n Rser=9.15m\nR244 m5 tap5 20.2m\n'
        s+=tp5(data,k,rc,lc,stack=True)
        seen.update('C'+str(i) for i in range(22,28))
        s+='Iina5 tap5 0 27u\n'
        if excite=='sps':
            pulse('pm','u8',10,115)
        else:
            pulse('pm','u8',115,115,False)
        for j in [14,17,19,24]:
            distributed=excite=='spread'
            gas=46.25 if distributed else 185
            on=(distributed or (j==14 and excite not in ['sps','dip']))
            pulse('g'+str(j),'u'+str(j),0,gas,on)
        if excite=='dip':
            s+='Iextra u14 0 185m\n'
    if wind:
        nodes+=['tap6','cn1','tp9','u6','u9']
        converter(47,'vin47',f,bat,f/bat/.9)
        caps('n47',[130,131,132,133])
        s+='D51 n47 p6 path5\nR243 p6 tap6 105.5m\nR216 tap6 0 101.1k\nIina6 tap6 0 27u\n'
        s+=wire('cn1','tap6','cn1',155,40,rc,lc,2)
        caps('cn1',[73,74])
        pulse('wind','cn1',16,16,False)
        s+=wire('13in','tap6','f13',8,40,rc,lc,1)
        bead(13,'f13','vin41')
        caps('vin41',[90])
        converter(41,'vin41',b,5.15,b/5.15/.9,True)
        caps('n41',[89])
        s+='D49 n41 tp9 path3\nR226 tp9 0 61.7k\n'
        s+=wire('9a','tp9','j9',189.51,30,rc,lc,1)
        s+=wire('9b','j9','p12',10,30,rc,lc,1)
        s+=wire('9c','p12','u6',2.624,20,rc,lc)
        s+=wire('9d','j9','u9',29,10,rc,lc,2)
        caps('p12',[12])
        caps('u9',[15])
        for c,(net,val) in data['caps'].items():
            if net=='3.3V_SENSOR_1' and c not in seen:
                assert c=='C157'
                s+=wire('157','u6','p157',1.906981,18,rc,lc)
                caps('p157',[157])
        pulse('rs','u6',2,60)
        s+='Iu9 u9 0 .1m\n'
    if sdp:
        nodes+=['tap10','u28']
        converter(42,'vin42',g,5,g/5/.9,True)
        caps('n42',[91])
        s+='D48 n42 p10 path3\nR245 p10 tap10 226m\nR219 tap10 0 63.07k\nIina10 tap10 0 25u\n'
        s+=wire('10a','tap10','p31',144,40,rc,lc,2)
        s+=wire('10b','p31','u28',3.8,20,rc,lc)
        caps('p31',[31])
        pulse('sdp','u28',.2,5.5)
    if ac:
        assert set(data['caps'])==seen, set(data['caps'])-seen
        s+=f'Iac 0 {excite} AC 1\n.ac dec 80 100 100Meg\n.save V({excite})\n'
    else:
        dt=1 if corner in ['fine','fast'] else 4
        s+=f'.tran 0 160u 0 {dt}n\n.save '+' '.join(f'V({n})' for n in nodes)+'\n'
        for n in nodes:
            s+=f'''.meas tran {n}_pre FIND V({n}) AT=19u
.meas tran {n}_min MIN V({n}) FROM=20u TO=140u
.meas tran {n}_plateau AVG V({n}) FROM=85u TO=95u
.meas tran {n}_max MAX V({n}) FROM=20u TO=140u
'''
    return s+'.end\n',nodes

def raw_data(path):
    header,block=path.read_bytes().split('Binary:\n'.encode('utf-16le'),1)
    text=header.decode('utf-16le')
    labels=[v.lower() for v in re.findall(r'(?m)^\s*\d+\s+(\S+)\s+\w+',text)]
    if "complex" in text:
        records=np.frombuffer(block,dtype='<c16').reshape(-1,len(labels))
        return labels,records[:,0].real,records[:,1:]
    rows=np.frombuffer(block,dtype=[('t','<f8'),('v','<f4',(len(labels)-1,))])
    return labels,np.abs(rows['t']),rows['v']

def run(spec):
    tag,corner,load,ac=spec
    name='_'.join(spec[:3])
    deck,nodes=circuit(input_data(tag),corner,load,ac)
    records=[]
    def readback(raw,dest,key):
        labels,t,v=raw_data(raw)
        assert len(t)>400 and np.all(np.diff(t)>=0)
        if ac:
            z=v[:,0]
            assert len(labels)==2 and labels[1]=='v('+load+')'
            np.savetxt(dest/(key+'.csv'),np.column_stack((t,abs(z),z.real,z.imag,np.angle(z,deg=True))),
                       header="Hz,ohm,real,imag,phase_deg",fmt='%.8g',delimiter=',',comments='')
            picks={}
            for f in [1e3,1e4,1e5,1e6,1e7]:
                picks['Z_'+str(int(f))+'Hz']=float(abs(z[np.argmin(abs(t-f))]))
            for bound in [1e6,1e7,1e8]:
                ix=np.argmax(np.where((t<=bound*1.0001)&(t>bound/10),abs(z),-1))
                picks['peak_to_'+str(int(bound))+'Hz']=float(abs(z[ix]))
                picks['at_'+str(int(bound))+'Hz']=float(t[ix])
            records.append(dict(board=tag,corner=corner,node=load,**picks))
        else:
            us=t*1e6
            # 谷值用未抽点数据计算，CSV 仅保留前后沿及每 25 个点。
            selected=(np.arange(len(us))%25==0)|((us>19.8)&(us<22.5))|((us>99.8)&(us<102.5))
            np.savetxt(dest/(key+'.csv'),np.column_stack((us[selected],v[selected])),
                       header=','.join(['us']+labels[1:]),fmt='%.8g',delimiter=',',comments='')
            for n in nodes:
                wave=v[:,labels.index('v('+n+')')-1]
                threshold={'tap5':4.8,'u14':4.8,'u17':4.8,'u19':4.8,'u24':4.8,'u8':4.5,
                           'tap10':3.1,'u28':3.0,'tp9':3.,'u6':3.,'lora':3.,'mcu':3.}.get(n,0.)
                below=np.diff(us)[(wave[:-1]<threshold)&(us[:-1]>=20)].sum()
                records.append(dict(board=tag,corner=corner,load=load,node=n,
                                    check_V=threshold,under_us=round(below,5),lowtime_us=round(us[np.argmin(wave)],5)))
    vals=run_case(args,'ac' if ac else 'tran',name,deck,readback)
    if not ac:
        for row in records:
            n=row['node']
            for field in ['pre','min','plateau','max']:
                row[field+'_V']=vals[n+'_'+field]
            row['drop_mV']=round(1000*(row['pre_V']-row['min_V']),3)
        print(name,' '.join(r['node']+' %.4f'%r['min_V'] for r in records),flush=True)
    return records

if __name__=='__main__':
    args=arguments()
    cases=[]
    for tag in ['PM2','v2.8']:
        if args.tag not in [tag,'both']:continue
        for corner in ['nom','stress']:
            for node in ['sys','vin53','aon','lora','mcu','tap5','u8','u14','u19','tap6','cn1','tp9','u6','tap10','u28']:
                cases.append((tag,corner,node,True))
        for corner in ['nom','stress','bias','fine','slow','fast']:
            loads=['gas','spread','wind','lora','sdp','sps','dip','overlap'] if corner in ['nom','stress'] else ['gas','lora','wind']
            for load in loads:
                cases.append((tag,corner,load,False))
    if args.cases:cases=[t for t in cases if '_'.join(t[:3]) in args.cases.split(',')]
    cases.sort(key=lambda c:(c[3],c[1]!='stress',c[2]))
    with ThreadPoolExecutor(args.jobs) as pool:
        result=list(pool.map(run,cases))
    for ac,fn in [(True,'impedance.csv'),(False,'transient.csv')]:
        save(('partial_' if args.cases else '')+fn,[r for t,rows in zip(cases,result) if t[3]==ac for r in rows])
