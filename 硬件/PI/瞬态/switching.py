"""TI 开关宏模型，TP5 负载阶跃与启动。模型文件由使用者提供。"""
from common import *

def circuit(tag,mode):
    data=input_data(tag)
    k=.4
    if mode in ['cap','lumped']:
        k=1.1
    net=tp5(data,k,1.2,1.)
    pulse='100n'
    stop='2050u'
    begin='1640u'
    end='1920u'
    applied='115m'
    more=''
    if mode in ['cap','lumped']:
        begin='3500u'
        end='3750u'
        stop='3900u'
        applied='300m'
        more='Cexternal u8 0 67.2u Rser=40m Lser=2n\n'
    if mode=='lumped':
        net='R213 tap5 cmp5 1960\nR214 cmp5 0 232\n'
        more='Ctotal tap5 0 93.16u Rser=35m\nR8 tap5 u8 25m\nR14 tap5 u14 200m'
        begin='2850u'
        end='3050u'
        stop='3100u'
    return f"""TI U53 model / {tag} / {mode} / U14 endpoint
.include TPS63061_TRANS.lib
Vsys vin 0 PWL(0 0 100u 0 120u 5.52)
XU53 sw1 vin aux en 0 0 0 pg out out sw2 TPS63061_TRANS
L21 sw1 sw2 1u Rser=27m
C144 aux 0 100n
C136 vin 0 10u
C137 vin 0 10u
C49 vin 0 10u
C139 out 0 5.5u Rser=20m
C140 out 0 5.5u Rser=20m
C141 out 0 5.5u Rser=20m
C142 out 0 5.5u Rser=20m
Ven en 0 PWL(0 0 180u 0 190u 3.3)
Vp pull 0 3.3
R74 pull pg 1Meg
R73 en 0 100k
Vgate gate 0 PWL(0 0 900u 0 920u 1)
BU54 out p5 I=V(gate)*min(table(V(out,p5),0,0,0.03,0.0001,0.04,0.1,0.057,0.2,0.08,0.3,0.13,0.5,0.24,1),table(V(p5),0,.25,.95,.25,5,1.3))
Rpath p5 src5 9.15m
R244 src5 tap5 20.2m
Cu54 tap5 0 0.5n Rser=80m
Rin tap5 0 670k
Bin tap5 0 I=10u*limit(V(tap5),0,1)
{net}{more}
Vcmd cmd 0 PULSE(0 {0 if mode!='step' else .185} {begin} {pulse} {pulse} 200u 5m)
Bco u14 0 I=V(cmd)*limit(V(u14)/3,0,1)
Bpm u8 0 I={applied}*limit(V(u8)/3,0,1)
.tran 0 {stop} 0 20n
.options method=gear trtol=2 threads=1 plotwinsize=0 measdgt=12
.save V(out) V(tap5) V(u8) V(u14) I(R244)
.meas tran pg_start WHEN V(tap5)=4.8361 RISE=1
.meas tran pg_low MIN V(tap5) FROM={begin} TO={end}
.meas tran gas_low MIN V(u14) FROM={begin} TO={end}
.meas tran sps_low MIN V(u8) FROM={begin} TO={end}
.meas tran gas_high MAX V(u14) FROM={begin} TO={stop}
.meas tran peak MAX I(R244) FROM=900u TO={stop}
.meas tran current AVG I(R244) FROM={begin} TO={end}
.meas tran peak_pre MAX V(out) FROM=180u TO=900u
.end
"""

def collect():
    records=[]
    for f in sorted((HERE/'switch').glob('*.log')):
        log=f.read_text('utf8')
        if 'Simulation Failed' in log:continue
        vals={k:float(v) for k,v in re.findall(r'(?m)^(\w+): .*?=([-+.\deE]+) FROM',log)}
        if len(vals)!=7:continue
        pg=float(re.search(r'(?m)^pg_start: .* AT ([.\deE+-]+)',log)[1])
        records.append(dict(case=f.stem,first_pg_ms=pg*1e3,**vals))
    save('switch.csv',records)

def run(pair):
    tag,mode=pair
    name=tag+'_'+mode
    s=circuit(tag,mode)
    if mode=='lumped':
        s=s.replace('Cu54 tap5 0 0.5n Rser=80m','').replace('method=gear ','')
    results=run_case(args,'switch',name,s)
    print(name,'completed',flush=True)

if __name__=='__main__':
    args=arguments()
    tests=[('PM2','step'),('v2.8','step'),('v2.8','cap'),('v2.8','lumped')]
    if args.cases:
        tests=[t for t in tests if '_'.join(t) in args.cases.split(',')]
    with ThreadPoolExecutor(args.jobs) as pool:
        list(pool.map(run,tests))
    collect()
