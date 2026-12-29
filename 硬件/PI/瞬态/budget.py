"""TP5 简化充放电，观察 100 ms 上电、150 ms 关断与外接电容预算。"""
from common import *
def case(tag,mode,ext):
    data=input_data(tag)
    local=sum(v[1] for v in data["caps"].values() if v[0]=='5V_SENSOR_2')
    high=mode!='typ'
    before=88*(1.2 if high else 1)
    after=local*(1.1 if high else 1)+ext*(1.2 if high else 1)
    v=5.34 if high else 5
    fall=.4704*(1+1960*.999/(232*1.001)) if high else .48*(1+1960/232)
    knee=.3 if mode=='stall' else 3.
    deck=f"""U54 budget / {tag} / {mode} / {ext} uF external nominal
* Isolated turn-on test. Converter settled at 4.99 V after the ramp.
V5 input 0 PWL(0 0 400u 4.99)
Vgate gate 0 PWL(0 0 1100u 0 1120u 1)
Bstart input y I=V(gate)*min(table(V(input,y),0,0,.03,.0001,.04,.1,.057,.2,.08,.3,.13,.5,.24,1),table(V(y),0,.25,.95,.25,5,1.3))
Rseries y tap 29.35m
Cstart tap 0 {after:.5f}u Rser=30m
Rpg tap 0 2192
Bconsumer tap 0 I=.300*limit(V(tap)/{knee},0,1)
* Separate shutdown test after an independent DC operating point.
Vini init 0 {v}
Ven en 0 PWL(0 1 999.99u 1 1000.01u 0)
.model iso SW(Ron=1m Roff=1T Vt=.5)
Sdis init pre en 0 iso
Cpre pre 0 {before}u
.model ch D(Ron=50m Roff=1T Vfwd={2 if high else 15}m)
Ddis pre mid ch
Rdis mid tp5 29.35m
Cdis tp5 0 {after:.5f}u
Rdivider tp5 0 2192
B54 pre 0 I={0 if high else 3.6}u*limit(V(pre)/2,0,1)
B61 tp5 0 I={-.5 if high else .1}u*limit(V(tp5)/2,0,1)
.tran 0 160m 0 20u
.options method=gear threads=1 plotwinsize=0 measdgt=12
.save V(tap) V(tp5) I(Rseries)
.meas tran start5 FIND V(tap) AT=5m
.meas tran settled MIN V(tap) FROM=95m TO=100m
.meas tran peak MAX I(Rseries) FROM=1m TO=20m
.meas tran pgdown WHEN V(tp5)={fall:.9g} FALL=1
.meas tran left FIND V(tp5) AT=151m
.end
"""
    name=f'{tag}_{mode}_{ext}'
    result=run_case(args,'budget',name,deck)
    # LTspice 报告 WHEN 的数值列在 AT 之后。
    text=(HERE/'budget'/(name+'.log')).read_text('utf8')
    down=1000*float(re.search(r'(?m)^pgdown: .* AT ([.\deE+-]+)',text)[1])-1
    return dict(board=tag,mode=mode,external_uF=ext,onboard_nom_uF=round(local,4),
                total_downstream_uF=round(after,5),pre_cap_uF=before,initial_V=v,
                turnon_knee_V=knee,volts_at_5ms=result['start5'],volts_95_100ms=result['settled'],
                pg_95_100ms=int(result['settled']>=4.8361),imax_A=result['peak'],pg_fall_V=fall,
                off_to_pg_ms=down,volts_after_150ms=result['left'],budget_100uF=int(after<=100))
if __name__=='__main__':
    args=arguments()
    tests=[(tag,mode,c) for tag in ('PM2','v2.8') for mode in ['typ','high','stall'] for c in [0,47,56,68,100]]
    with ThreadPoolExecutor(args.jobs) as pool:
        results=list(pool.map(lambda t:case(*t),tests))
    save('budget.csv',results)
    print('rows',len(results))
