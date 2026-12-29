"""按通道电流复算并发供电。所有电流用 A，铜阻用 mΩ，端子压差用 mV。"""
import csv, json, os, math
from pathlib import Path
import numpy as np

here=Path(__file__).resolve().parent
run=here/os.environ['KA_LABEL']
nets=json.loads(Path(os.environ['KA_NET']).read_text('utf-8-sig'))['components']
parts={p['props']['Designator']:p for p in nets.values()}
def resistance(ref):
    raw=parts[ref]['props']['Value'].replace(' ','').replace('Ω','').rstrip('R')
    if raw.endswith('k'):return float(raw[:-1])*1000
    if raw.endswith('m'):return float(raw[:-1])/1000
    return float(raw)
def net(ref):
    k,p=ref.split('.')
    return parts[k]['pinInfoMap'][p]['net']
def read(p):
    with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def write(p,rows):
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        for row in rows:w.writerow({k:round(float(v),9) if isinstance(v,(float,np.floating)) else v for k,v in row.items()})

# 接口到电源网络，功耗监测器的正、负输入。TP9 只有就绪检测。
sensors={
  6: ('U47.9','U51','U47.11','R243','U61.12','U61.11'),
  5: ('U53.9','U54','U53.11','R244','U61.15','U61.14'),
  10:('L17.2','U48','U42.8','R245','U61.2','U61.1'),
  9: ('L15.2','U49','U41.8','','','')}
pgr={5:('R213','R214','U55'),6:('R215','R216','U56'),9:('R225','R226','U58'),10:('R217','R219','U57')}
def pg_params(n,k):
    top,low,chip=pgr[n]
    ru=(resistance(top)+(resistance('R218') if n==10 else 0))*(1+.001*k)
    rl=resistance(low)*(1-.001*k)
    bias={-2:-100e-9,2:100e-9}.get(k,10e-12)
    ref=.51 if k>0 else (.49 if k<0 else .50)
    return ru,rl,bias,ref*(1+ru/rl)+bias*ru,ref*.96*(1+ru/rl)+bias*ru

def evaluate(v,option,k,db):
    name=v['case']+'_'+option+'_'+str(k)
    case=dict(id=name,case=v['case'],input=option,corner=k)
    factor=1+.00393*(v['cu_C']-20)
    Z={q['net']:np.array(q['Z_mohm'])*factor for q in db}
    tables={q['net']:q['ports'] for q in db}
    owner={r:n for n,items in tables.items() for r in items}
    d={r:0 for r in owner}
    i_div={n:0 for n in sensors}
    ip={n:10e-6 for n in sensors if n!=9}
    im={n:17e-6 for n in ip}
    chip={n:0 for n in sensors}
    reg={n:v[f'v{n}'] for n in sensors}
    # U61 按转换期间 450 μA。上拉耗流和其他小负载归入 MCU 工况。
    mcu=v['mcu_mA']*.001
    radio=v['radio_mA']*.001
    rs=v['rs_mA']*.001
    sdp=v['sdp_mA']*.001
    wind=.016
    air=v['gas_mA']*.001
    pm=v['pm_mA']*.001
    source=v['source_V'] if option!='DC' else 12.
    eta=v['eta']
    ib=v['v8']/resistance('R227')
    i8=mcu+radio+.00045+ib
    i20=0.100
    i41=.042
    i42=.004
    vsys=source if option!='DC' else 6.4
    old=np.zeros(10)
    def drop(a,b):
        assert owner[a]==owner[b]
        return (d[a]-d[b])/1000
    def inject(a,b,i):
        assert owner[a]==owner[b]
        current[a]+=i
        current[b]-=i
    def feed(a,b,g,h,i):
        inject(a,b,i)
        inject(g,h,i)
    def ch_drop(n,i):
        if n==9 and v['hot']:
            return np.interp(i,[0,.1,.2,.3],[48,48,78,110])*.001
        if n==6 and v['hot']:
            return np.interp(i,[0,.1,.2,.3],[40,40,57,80])*.001
        if n!=5:return v['drop'+str(n)+'_mV']*.001
        # CH213K 5V 压降曲线。两个相邻电流点之间线性插值。
        mv=[20,32,48,80] if v['hot']==0 else [40,57,80,130]
        return np.interp(i,[.1,.2,.3,.5],mv)*.001
    # 调整 U41/U42/U20 输入电流、比较器分压和 INA3221 偏流，
    # 直到全部主干电流和 SYS 电压相邻两次迭代的变化足够小。
    for iteration in range(30):
        current={r:0. for r in d}
        load={5:pm+4*air,6:wind+i41,9:rs,10:sdp}
        sh={n:load[n]+i_div[n]+im.get(n,0) for n in sensors}
        out={n:sh[n]+ip.get(n,0) for n in sensors}
        for n,(src,sw,g,r,plus,minus) in sensors.items():
            top,low,comp=pgr[n]
            inject(src,sw+'.3',out[n])
            chip[n]=reg[n]-drop(src,sw+'.3')-ch_drop(n,out[n])
            p=sw+'.2'
            if r:
                inject(p,r+'.1',sh[n])
                feed(p,plus,'U61.3',g,ip[n])
                feed(r+'.2',minus,'U61.3',g,im[n])
                chip[n]-=drop(p,r+'.1')+sh[n]*resistance(r)*(1+.01*(k>0)-.01*(k<0))
                p=r+'.2'
            feed(p,top+'.1',low+'.1',g,i_div[n])
        feed('R244.2','U8.1','U8.5','U53.11',pm)
        for ref in ('U14','U17','U19','U24'):
            feed('R244.2',ref+'.2',ref+'.1','U53.11',air)
        feed('R243.2','CN1.4','CN1.1','U47.11',wind)
        feed('U49.2','U6.8','U6.5','U41.8',rs)
        feed('R245.2','U28.7','U28.6','U42.8',sdp)
        feed('U50.2','U1.24','U1.23','U20.8',radio)
        inject('U50.2','L3.1',i8-radio)
        feed('L3.2','U26.24','U26.23','U20.8',mcu)
        feed('L3.2','U61.16','U61.3','U20.8',.00045)
        inject('R227.1','U20.8',ib)
        i7=i20+i42
        inject('U46.9','U52.3',i7)
        inject('L14.2','U50.3',i8)
        vin={}
        for a,b,c,g,i in [('U52.2','L12','U20','U46.11',i20),('R243.2','L13','U41','U47.11',i41),('U52.2','L16','U42','U46.11',i42)]:
            inject(a,b+'.1',i)
            feed(b+'.2',c+'.6',c+'.8',g,i)
            vs=chip[6] if b=='L13' else v['v7']-drop('U46.9','U52.3')-v['drop7_mV']*.001
            vin[c]=vs-drop(a,b+'.1')-.040*i-drop(b+'.2',c+'.6')-drop(c+'.8',g)
        sendfb=reg[6]/(resistance('R220')+resistance('R221'))
        inject('R221.2','U47.11',sendfb)
        pwr={46:v['v7']*i7,47:reg[6]*(out[6]+sendfb),53:reg[5]*out[5]}
        input_v={}
        isys=0
        for u in (46,47,53):
            b=f'U{u}.2'
            g=f'U{u}.11'
            input_v[u]=vsys-drop('U22.25',b)-drop(g,'U22.27')
            amps=pwr[u]/eta/input_v[u]
            feed('U22.25',b,g,'U22.27',amps)
            isys+=amps
        # 单向放电或外部供电，禁充。电池回路外加电阻为估计，分列报告。
        if option=='DC':
            ia=vsys*isys/eta/source
            inject('U7.1','F1.1',ia)
            for a,b,c in [('1','15','2'),('2','16','3')]:
                inject('F1.2','U21.'+a,ia/2)
                inject('U21.'+b,'U22.'+c,ia/2)
            inject('U22.27','U7.2',ia)
            paths=[]
            extra=0.
        else:
            ia=isys
            paths=[('CN2.1','R228.1'),('R228.2','U5.2'),('R11.1','R229.2'),('R229.1','CN2.2')] if option=='A' else [
                ('CN3.3','R230.1'),('R230.2','U5.2'),('R11.1','R231.2'),('R231.1','Q4.2'),
                ('Q4.3','Q3.3'),('Q3.2','R232.2'),('R232.1','CN3.1')]
            for a,b in paths:inject(a,b,ia)
            for p in ('U22.22','U22.23'):inject('U5.3',p,ia/2)
            inject('U22.27','R11.2',ia)
            extra=.120+.030+.020+.002+resistance('R11')
            if option=='B':extra+=.060+resistance('R232')
        # 每张铜网分别满足电流守恒，同时求各层互阻产生的地差。
        loss={}
        for n,refs in tables.items():
            j=np.array([current[p] for p in refs])
            assert abs(j.sum())<1e-10
            u=Z[n]@j
            d.update(zip(refs,u))
            loss[n]=float(j@u)
        if option=='DC':
            entrance=drop('U7.1','F1.1')+drop('U22.27','U7.2')
            for a,b,c in [('1','15','2'),('2','16','3')]:
                entrance+=(drop('F1.2','U21.'+a)+drop('U21.'+b,'U22.'+c))/2
        else:
            entrance=sum(drop(a,b) for a,b in paths)+drop('U22.27','R11.2')
            entrance+=sum(drop('U5.3',p)/2 for p in ('U22.22','U22.23'))
            vsys=source-entrance-ia*extra
        i20=i8*v['v8']/(.90*vin['U20'])
        i41=out[9]*reg[9]/(.90*vin['U41'])
        i42=out[10]*reg[10]/(.90*vin['U42'])
        tap={}
        for n,(_,sw,g,r,plus,minus) in sensors.items():
            top,low,cmp=pgr[n]
            p=r+'.2' if r else sw+'.2'
            tap[n]=chip[n]-drop(p,top+'.1')-drop(cmp+'.2',g)
            ru,rl,bias,up,down=pg_params(n,k)
            i_div[n]=(tap[n]-drop(low+'.1',cmp+'.2')+bias*rl)/(ru+rl)
            if r:im[n]=10e-6+(chip[n]-drop(p,minus)-drop('U61.3',g))/670000
        vector=np.array([isys,vsys,i20,i41,i42,*i_div.values(),ia])
        delta=max(abs(vector-old))
        if delta<1e-11:break
        old=vector
    assert delta<1e-11,name
    return outputs(case,k,v,locals())
def outputs(case,k,v,m):
    d=m['d']
    drop=m['drop']
    chip=m['chip']
    # 每个端口用自己的回流焊盘作参考，保留共享地平面带来的差别。
    def rail(n,ref,ret):
        _,sw,g,r,plus,minus=sensors[n]
        return chip[n]-drop(r+'.2' if r else sw+'.2',ref)-drop(ret,g)
    pg=[]
    kelvin=[]
    for n,(src,sw,g,r,plus,minus) in sensors.items():
        top,low,cmp=pgr[n]
        ru,rl,bias,up,down=pg_params(n,k)
        actual=m['tap'][n]+drop(low+'.1',cmp+'.2')*ru/rl
        margin=actual-up
        pg.append(dict(**case,rail='TP'+str(n),tp_V=rail(n,'TP'+str(n)+'.1',g),
            tap_V=m['tap'][n],return_delta_uV=drop(low+'.1',cmp+'.2')*1e6,comp_gnd_mV=drop(cmp+'.2',g)*1000,
            up_V=up,down_V=down,margin_mV=margin*1000,hold_mV=(actual-down)*1000,
            min_source_at_fixed_load_V=m['reg'][n]-margin,first_pg=int(margin>0),held_pg=int(actual>down)))
        if not r:continue
        sh=m['sh'][n]
        z=resistance(r)*(1+.01*(k>0)-.01*(k<0))
        pos=drop(plus,r+'.1')
        neg=drop(minus,r+'.2')
        error=pos-neg
        bus=rail(n,minus,'U61.3')
        kelvin.append(dict(**case,shunt=r,rail='TP'+str(n),actual_mA=sh*1000,divider_mA=m['i_div'][n]*1000,
            feed_copper_mV=1000*drop(sw+'.2',r+'.1'),shunt_mV=1000*sh*z,
            shunt_mW=1000*sh**2*z,pos_error_uV=1e6*pos,neg_error_uV=1e6*neg,diff_error_uV=1e6*error,
            diff_error_pct=100*error/(z*sh),equiv_current_uA=error/z*1e6,
            pos_pin_V=bus+sh*z+error,neg_pin_V=bus,chip_minus_local_gnd_uV=drop('U61.3',g)*1e6,
            shunt_lsb=error/40e-6,adc_mA=round((sh*z+error)/40e-6)*.04/resistance(r),
            bus_minus_tp_mV=(bus-rail(n,'TP'+str(n)+'.1',g))*1000))
    i8=m['i8']
    vout=v['v8']-v['drop8_mV']/1000-drop('L14.2','U50.3')
    v1=vout-drop('U50.2','U1.24')-drop('U1.23','U20.8')
    bus=vout-drop('U50.2','L3.1')-.040*(i8-m['radio'])
    v26=bus-drop('L3.2','U26.24')-drop('U26.23','U20.8')
    v61=bus-drop('L3.2','U61.16')-drop('U61.3','U20.8')
    gas={r:rail(5,r+'.2',r+'.1') for r in ['U14','U17','U19','U24']}
    um=rail(5,'U8.1','U8.5')
    w=rail(6,'CN1.4','CN1.1')
    volt=dict(**case,U1_V=v1,U26_V=v26,U61_V=v61,U6_V=rail(9,'U6.8','U6.5'),U28_V=rail(10,'U28.7','U28.6'),
        CN1_V=w,wind_V=w-v['wind_ohm']*m['wind'],U8_V=um,SPS30_V=um-.2*m['pm'],
        **{r+'_V':val for r,val in gas.items()},gas_min_V=min(gas.values()),
        U61_BUS2_V=rail(5,'U61.14','U61.3'),U61_BUS3_V=rail(10,'U61.1','U61.3'))
    checks={'U1_V':2.,'U26_V':1.71,'U61_V':2.7,'U6_V':3.,'U28_V':3.,'SPS30_V':4.5,'U61_BUS2_V':4.8,'U61_BUS3_V':3.1}
    volt['under_min']=' '.join(r for r,l in checks.items() if volt[r]<l)
    ret={r:drop(r,'U22.27')*1000 for r in ('R11.2','U20.8','U41.8','U42.8','U46.11','U47.11','U53.11','U1.23','U26.23','U61.3','U6.5','U28.6','CN1.1','U8.5','U14.1','U17.1','U19.1','U24.1')}
    grounds=dict(**case,**ret,delta_span_mV=max(0,max(ret.values()))-min(0,min(ret.values())),U61_vs_MCU_mV=drop('U61.3','U26.23')*1000)
    details=[]
    for netname,refs in m['tables'].items():
        details.append(dict(**case,net=netname,current_A=sum(abs(m['current'][r]) for r in refs)/2,loss_mW=m['loss'][netname]))
    ia=m['ia']
    r11=drop('U11.4','R11.2')-drop('U11.2','R11.1')
    bms=drop('U59.5','R232.2')-drop('U59.6','R232.1')
    supply=dict(**case,copper_C=v['cu_C'],source_V=m['source'],input_A=ia,sys_A=m['isys'],sys_V=m['vsys'],
        entry_copper_mV=m['entrance']*1000,non_copper_mV=m['extra']*ia*1000,
        **{f'U{u}_Vin_V':m['input_v'][u] for u in (46,47,53)},
        U53_loop_mV=(m['vsys']-m['input_v'][53])*1000,
        R11_body_mV=1000*ia*resistance('R11') if m['option']!='DC' else '',
        R11_cu_error_uV=r11*1e6 if m['option']!='DC' else '',
        R232_body_mV=1000*ia*resistance('R232') if m['option']=='B' else '',
        R232_cu_error_uV=bms*1e6 if m['option']=='B' else '',
        all_copper_mW=sum(m['loss'].values()),ground_mW=m['loss']['GND'],iterations=m['iteration']+1)
    extra=dict(**case,rs_mA=v['rs_mA'],U41_V=v['v9'],U49_mV=1000*m['ch_drop'](9,m['out'][9]),
      U49_to_U6_mV=drop('U49.2','U6.8')*1e3,U49_to_R225_mV=drop('U49.2','R225.1')*1e3,
      U6_V=volt['U6_V'],U6_margin_mV=(volt['U6_V']-3)*1000,
      U58_margin_mV=next(x['margin_mV'] for x in pg if x['rail']=='TP9'),
      TP6_total_mA=m['out'][6]*1000,U56_margin_mV=next(x['margin_mV'] for x in pg if x['rail']=='TP6'))
    return dict(rs=[extra],sense=pg,kelvin=kelvin,loads=[volt],ground=[grounds],supply=[supply],loss=details)

def main():
    import hashlib
    inputs={}
    for r in ['R11','R213','R214','R215','R216','R217','R218','R219','R220','R221','R225','R226','R227','R228','R229','R230','R231','R232','R243','R244','R245']:
        inputs[r]=resistance(r)
    data=dict(netlist_sha256=hashlib.sha256(Path(os.environ['KA_NET']).read_bytes()).hexdigest(),
              resistors_ohm=inputs,device={r:parts[r]['props'].get('Manufacturer Part') for r in ('U1','U6','U20','U22','U26','U28','U41','U42','U46','U47','U48','U49','U50','U51','U52','U53','U54','U55','U56','U57','U58','U61')})
    (run/'inputs.json').write_text(json.dumps(data,indent=2,ensure_ascii=False),'utf8')
    load=[]
    for x in read(here/'cases.csv'):
        load.append({k:(v if k=='case' else float(v)) for k,v in x.items()})
    for tag in ['fine','base','pad40','pad85']:
        folder=run/tag
        if not folder.exists():continue
        db=json.loads((folder/'ports.json').read_text('utf8'))
        for z in db:
            for pin in z['ports']:
                assert net(pin)==z['net'],(pin,net(pin),z['net'])
        allrows={}
        for v in load:
            for option in ('A','B','DC'):
                for k in (-2,-1,0,1,2):
                    if tag!='fine' and (v['case']!='E' or k!=2):continue
                    for t,rows in evaluate(v,option,k,db).items():allrows.setdefault(t,[]).extend(rows)
        del allrows['rs']
        for key,rows in allrows.items():write(folder/(key+'.csv'),rows)
        if tag=='fine':
            rs_rows=[]
            e=next(v for v in load if v['case']=='E')
            for upstream in (3.24,3.20):
                for ma in (5,30,60,80,100,120,150,180,200):
                    v=dict(e,rs_mA=ma,v9=upstream,case=f'RS{round(100*upstream)}_{ma}')
                    for k in (1,2):rs_rows.extend(evaluate(v,'A',k,db)['rs'])
            write(folder/'rs485.csv',rs_rows)
        print(tag,len(allrows['loads']),len(allrows['sense']))
if __name__=='__main__':main()
