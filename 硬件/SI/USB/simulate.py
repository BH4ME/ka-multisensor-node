"""Run the KA board SI cases with ngspice, preserving decks, logs and traces."""
from pathlib import Path
import csv,sys,json,os,platform
from itertools import product
import numpy as np
from ng import Ngspice
from section import solve

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'results'
OUT.mkdir(exist_ok=True)
BOARD=json.loads((ROOT/'inputs/board.json').read_text(encoding='utf-8'))
VIA_MM=.0254*(sum(v['thickness'] for v in BOARD['stack'].values())-BOARD['stack']['1']['thickness'])
assert len(BOARD['stack'])==11
def write(filename,data):
    with (OUT/filename).open('w',encoding='utf-8-sig',newline='') as fp:
        wr=csv.DictWriter(fp,fieldnames=list(data[0]))
        wr.writeheader()
        wr.writerows(data)

def evaluate():
    profile=BOARD['stack']['365']
    inputs=dict(h=profile['thickness'],er=profile['permittivity'])
    # A second conductor >=80 mil away approximates an isolated single trace.
    field={}
    for w in sorted({n['width_mil'] for n in NETS}):
        p=solve(w=float(w),g=80,side=0,**inputs)
        field['width'+w]=dict(width_mil=w,cap_pF_m=p['c_odd_pf_m'],
                               z_ohm=p['z_diff_ohm']/2,delay_ps_mm=p['delay_ps_mm'])
    write('line_parameters.csv',list(field.values()))
    # Average the two symmetric approximations for the asymmetric USB pair.
    values=[solve(w=BOARD['pair']['width'],g=BOARD['pair']['spacing'],side=gap,**inputs)
            for gap in BOARD['pair']['median_side_mil']]
    field['usb']={k:sum(r[k] for r in values)/2 for k in values[0]}
    write('usb_effective.csv',values)
    return field

DECK=ROOT/'decks'
DECK.mkdir(exist_ok=True)
TRACES={}
LOG=[]


def load(table):
    with (ROOT/'inputs'/table).open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


NETS=load('nets.csv')
USB=load('usb.csv')
REF=load('projection.csv')


def records(net):
    return [x for x in NETS if x['net']==net]


def length(net):
    return sum(float(x['length_mm']) for x in records(net))


def pcb_cap(net):
    return .4*int(records(net)[0]['vias_whole_net'])+sum(
        FIELD['width'+x['width_mil']]['cap_pF_m']*float(x['length_mm'])/1000 for x in records(net))


def run(key,text,step,tstop,nodes,keep=False):
    text=key+' | KA 2S SI\n'+text.strip()+f'\n.save time '+ ' '.join('v('+n+')' for n in nodes)
    text+=f'\n.options reltol=0.0001 method=trap\n.tran {step}n {tstop}n 0 {step}n\n.end\n'
    if keep:
        (DECK/(key+'.cir')).write_text(text,encoding='ascii')
    arr,log=SPICE.solve(text,nodes)
    LOG.append(key+'\n'+log)
    data=np.array(arr)
    data[0]*=1e9
    assert np.all(np.isfinite(data)) and data[0,-1]>tstop-.01,key
    if keep:
        TRACES[key]=data
        np.savetxt(OUT/(key+'.csv.gz'),data.T[::3],delimiter=',',fmt='%.9g',comments='',
                   header='time_ns,'+','.join(n+'_V' for n in nodes))
    return data


def cross(t,y,threshold):
    ids=np.flatnonzero((y[1:]>=threshold)&(y[:-1]<threshold))
    if len(ids)==0:
        return float('nan')
    i=ids[0]
    return t[i]+(threshold-y[i])*(t[i+1]-t[i])/(y[i+1]-y[i])


def usb():
    # Each leg uses the odd-mode impedance. Only one orientation is connected.
    rows=[]
    for face,cable,rout,tr,esd in product('AB',(1,5),(28,36,44),(4,12),(.3,1,5)):
        path=next(x for x in USB if x['route']==face)
        mm=float(path['plus_mm'])
        stub=length('USB_1_P')-mm
        f0=FIELD['usb']
        near_ps=mm*f0['delay_ps_mm']+float(path['plus_via_count'])*VIA_MM*6.8
        branch_pf=stub*f0['c_odd_pf_m']/1000+esd+3*.4+1
        key=f'usb_{face}_{cable}m_{rout}R_{tr}ns_{esd}p'
        ui=1000/12
        s=f"""* 12 Mbit/s FS device to host, differential pair by odd-mode half lines
Vs supply 0 3.3
Rpup dp supply 1500
Vp srcp 0 PULSE(0 3.3 10n {tr*1.25}n {tr*1.25}n {ui-tr*1.25}n {2*ui}n)
Vn srcn 0 PULSE(3.3 0 10n {tr*1.25}n {tr*1.25}n {ui-tr*1.25}n {2*ui}n)
"""
        for side in ('p','n'):
            s+=f"""R{side} src{side} d{side} {rout}
Tline{side} d{side} 0 cn{side} 0 z0={f0['z_diff_ohm']/2:.7g} td={near_ps:.6f}p
Cstub{side} cn{side} 0 {branch_pf:.6f}p
Tcable{side} cn{side} 0 host{side} 0 z0=45 td={5*cable}n
Rhost{side} host{side} 0 15k
Chost{side} host{side} 0 5p
"""
        keep=True
        t,p,n,cp,cn=run(key,s,.04,202,['hostp','hostn','cnp','cnn'],keep)
        y=p-n
        first=cross(t,y,0)
        second=cross(t,-y,0) if y[0]>0 else cross(t[t>first+.5*ui],-y[t>first+.5*ui],0)
        negative=(t>second+.40*ui)&(t<second+.60*ui)
        window=(t>first+.40*ui)&(t<first+.60*ui)
        rows.append(dict(case=key,face=face,cable_m=cable,rout_ohm=rout,edge_ns=tr,esd_pF=esd,
                         pcb_mm=mm,extra_branch_mm=stub,pcb_ps=near_ps,
                         first_zero_ns=first-10,peak_diff_V=y[t<first+ui].max(),
                         peak_DP_V=max(p),min_DP_V=min(p),zero_cross_count=int(np.sum(np.diff(np.signbit(y[(t>first-5)&(t<first+.75*ui)])))),
                         negative_mid_margin_V=-y[negative].max(),middle40_60_min_V=y[window].min(),middle40_60_max_V=y[window].max(),
                         rise_10_90_host_DP_ns=cross(t,p,2.97)-cross(t,p,.33)))
    write('usb.csv',rows)
    return rows


def main():
    global SPICE,FIELD
    library=Path(sys.argv[1] if len(sys.argv)>1 else os.environ.get('NGSPICE_DLL','D:/Kicad_10/bin/ngspice.dll')).resolve()
    FIELD=evaluate()

    SPICE=Ngspice(library)
    SPICE.api.ngSpice_Command(b'version')
    LOG.append(BOARD['sha256']+'\n'+platform.python_version()+'\n'+'\n'.join(SPICE.output))
    for function in (usb,):
        records_done=function()
        print(function.__name__,len(records_done),'runs',flush=True)
        (OUT/'ngspice.log').write_text('\n\n'.join(LOG),encoding='utf-8')



if __name__=='__main__':
    main()

