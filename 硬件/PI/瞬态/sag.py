"""在 U53 已稳压运行时，注入输出跌落，计算 TP5 低压持续时间和门限穿越。"""
from pdn import raw_data,circuit
from common import *
import numpy as np

def simulate(case):
    tag,mV,width=case
    data=input_data(tag)
    deck,_=circuit(data,'stress','dip',False)
    # 定义平台宽度，不包括两侧各 0.5 us 斜坡。
    pulse=f'Vdip n53 ab PWL(0 0 20u 0 20.5u {mV}m {20.5+width}u {mV}m {21+width}u 0)'
    deck=re.sub(r'(?m)^Vdip .*$',pulse,deck)
    deck=deck[:deck.index('.tran 0')]+f'''.tran 0 {80+width}u 0 5n
.save V(tap5) V(u8) V(u14)
.meas tran board_min MIN V(tap5)
.meas tran sps_min MIN V(u8)
.meas tran gas_min MIN V(u14)
.end
'''
    result=dict(board=tag,dip_mV=mV,width_us=width)
    def read_wave(raw,dest,key):
        labels,t,values=raw_data(raw)
        assert np.all(np.diff(t)>=0)
        def channel(name):
            return values[:,labels.index('v('+name+')')-1]
        v=channel('tap5')
        dt=1e6*np.diff(t)
        result.update(under4800_us=round(np.sum(dt[v[:-1]<4.8]),4),
                      nominal_under_pg_us=round(np.sum(dt[v[:-1]<.48*(1+1960/232)]),4),
                      u8_under4500_us=round(np.sum(dt[channel('u8')[:-1]<4.5]),4))
        for corner,vin in zip(['low','nom','high'],[.4704,.48,.4896]):
            tol={'low':-.001,'nom':0.,'high':.001}[corner]
            threshold=vin*(1+1960*(1+tol)/232/(1-tol))
            result['cross_'+corner]=int(v.min()<threshold)
        subset=np.arange(len(t))%15==0
        np.savetxt(dest/(key+'.csv'),np.column_stack((1e6*t[subset],values[subset])),
                   header=','.join(['us']+labels[1:]),delimiter=',',fmt='%.8g',comments='')
    vals=run_case(args,'sag',f'{tag}_{mV}mV_{width}us',deck,read_wave)
    result.update({key:vals[key] for key in ['board_min','sps_min','gas_min']})
    return result

if __name__=='__main__':
    args=arguments()
    rows=[(tag,mv,duration) for tag in ['PM2','v2.8'] for mv in [200,450] for duration in [1,3,10,40,200]]
    with ThreadPoolExecutor(args.jobs) as pool:
        save('sag.csv',list(pool.map(simulate,rows)))
