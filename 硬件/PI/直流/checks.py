"""独立注入电池或外部入口电流，检查网格及接触面灵敏度，比较两板。"""
from system_dc import run,here,read,write,net
import json
import numpy as np

def entrance(db):
    paths={
      'A':[('CN2.1','R228.1'),('R228.2','U5.2'),('R11.1','R229.2'),('R229.1','CN2.2')],
      'B':[('CN3.3','R230.1'),('R230.2','U5.2'),('R11.1','R231.2'),('R231.1','Q4.2'),
           ('Q4.3','Q3.3'),('Q3.2','R232.2'),('R232.1','CN3.1')],
      'DC':[('U7.1','F1.1'),('U22.27','U7.2')]}
    totals=[]
    data=[]
    for mode,series in paths.items():
        currents={r:0. for z in db for r in z['ports']}
        def send(a,b,i):
            currents[a]+=i
            currents[b]-=i
        for a,b in series:send(a,b,1.)
        if mode=='DC':
            for a,b,c in [('1','15','2'),('2','16','3')]:
                send('F1.2','U21.'+a,.5)
                send('U21.'+b,'U22.'+c,.5)
        else:
            for p in ('U22.22','U22.23'):send('U5.3',p,.5)
            send('U22.27','R11.2',1.)
        for t in (20,60):
            by_net={}
            for z in db:
                j=np.array([currents[r] for r in z['ports']])
                if not np.any(j):continue
                assert abs(sum(j))<1e-10
                by_net[z['net']]=float(j@np.array(z['Z_mohm'])@j)*(1+.00393*(t-20))
            assert all(x>0 for x in by_net.values())
            total=sum(by_net.values())
            for n,r in by_net.items():
                data.append(dict(input=mode,copper_C=t,net=n,R_mohm=r,share_pct=r/total*100))
            for amps in (.25,.5,1.,2.):
                totals.append(dict(input=mode,copper_C=t,A=amps,R_mohm=total,drop_mV=amps*total,
                                   copper_mW=amps**2*total,largest_net=max(by_net,key=by_net.get)))
    write(run/'entry.csv',totals)
    write(run/'entry_detail.csv',data)

def compare(folder1,folder2):
    rows=[]
    keys={
       'sense':['margin_mV','hold_mV','return_delta_uV'],
       'loads':['U1_V','U26_V','U61_V','U6_V','U28_V','wind_V','SPS30_V','gas_min_V'],
       'kelvin':['diff_error_uV','equiv_current_uA','feed_copper_mV'],
       'supply':['entry_copper_mV','U53_loop_mV','R11_cu_error_uV','R232_cu_error_uV','all_copper_mW'],
       'ground':['U61_vs_MCU_mV','delta_span_mV'],
       'resistance':['R20_mohm']}
    for table,items in keys.items():
        def select(folder):
            result={}
            for r in read(folder/(table+'.csv')):
                if table=='resistance':name=r['src']+' -> '+r['dst']
                else:
                    if r['case']!='E' or r['corner']!='2':continue
                    name=r['input']+(' '+r['rail'] if 'rail' in r else '')
                result[name]=r
            return result
        a,b=select(folder1),select(folder2)
        assert a.keys()==b.keys()
        for label,r in a.items():
            for key in items:
                if not r[key]:continue
                val,other=float(r[key]),float(b[label][key])
                rows.append(dict(table=table,point=label,metric=key,first=val,second=other,delta=other-val,
                                 relative_pct=100*(other-val)/val if abs(val)>1e-9 else ''))
    return rows

if __name__=='__main__':
    db=json.loads((run/'fine/ports.json').read_text('utf8'))
    entrance(db)
    pcb=here.parents[1]/'PCB/检查/PCB网表.json'
    if run.name=='v2.8' and pcb.exists():
        raw=json.loads(pcb.read_text('utf-8-sig'))['components']
        parts={v['props']['Designator']:v for v in raw.values()}
        rows=[]
        for group in db:
            for pin in group['ports']:
                ref,i=pin.split('.')
                exported=parts[ref]['pinInfoMap'][i]['net']
                assert net(pin)==group['net']==exported,pin
                rows.append(dict(pin=pin,copper_net=group['net'],pcb_net=exported,schematic_net=net(pin)))
        write(run/'netcheck.csv',rows)
    write(run/'mesh.csv',compare(run/'base',run/'fine'))
    pad=[]
    for tag,frac in [('pad40',.40),('fine',.64),('pad85',.85)]:
        for r in read(run/tag/'kelvin.csv'):
            if r['id']=='E_A_2':
                pad.append(dict(fraction=frac,shunt=r['shunt'],diff_error_uV=r['diff_error_uV'],lsb=r['shunt_lsb']))
    write(run/'contact.csv',pad)
    if run.name=='v2.8' and (here/'PM2/fine/ports.json').exists():
        write(here/'PM2_v2.8.csv',compare(here/'PM2/fine',run/'fine'))
