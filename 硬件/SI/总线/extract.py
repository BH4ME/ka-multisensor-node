"""从原生工程提取焊盘、线长、过孔和参考地。只读工程及固件。"""
import csv
import json
import math
import re
import sys
import hashlib
from pathlib import Path
from collections import Counter, defaultdict
from epro import board_data, pads, transform
from projection import planes, routes, save, LABELS
import projection
from section import solve

ROOT = Path(__file__).resolve().parent


def dump(folder, name, doc):
    (folder/name).write_text(json.dumps(doc, indent=2, ensure_ascii=False), encoding='utf8')


def firmware(fw, dest):
    board = fw/'board/stm32u073'
    core = board/'cubemx/Core/Src'
    files = [core/'stm32u073_peripherals.c', core/'system_stm32u0xx.c',
             board/'stm32u073_schematic_contract.h', board/'stm32u073_board.c']
    lines = {}
    for f in files:
        src = f.read_text(encoding='utf-8-sig')
        lines[f.name] = dict(sha256=hashlib.sha256(f.read_bytes()).hexdigest(),
            lines={i:s.strip() for i,s in enumerate(src.splitlines(),1)
                   if re.search(r'HSI_VALUE|KA_I2C[12]_TIMING|SYSCLKSource|CLKDivider|GPIO_SPEED|SPI_BAUDRATE|init_uart_common|UART_PARITY|SPI_PHASE|SPI_POLARITY',s)})
    dump(dest,'firmware_lines.json',lines)
    src = '\n'.join(f.read_text(encoding='utf-8-sig') for f in files)
    assert 'RCC_SYSCLKSOURCE_HSI' in src and 'SPI_PHASE_1EDGE' in src
    hz = int(re.search(r'#define\s+HSI_VALUE\s+\((\d+)',src)[1])
    speed = int(re.search(r'BAUDRATEPRESCALER_(\d+)',src)[1])
    rates = {'hsi_Hz':hz,'spi_Hz':hz/speed}
    for i in (1,2):
        rates['i2c'+str(i)] = re.search(r'#define KA_I2C'+str(i)+r'_TIMING (0x\w+)u',src)[1]
    for i in (1,2,3,4):
        rates['uart'+str(i)] = int(re.search(r'init_uart_common\(&huart'+str(i)+r', \w+, (\d+)',src)[1])
    return rates


def read_parts(project, docs, board, attrs):
    parts = {}
    for p in attrs.values():
        if 'Designator' not in p or p.get('Device') not in docs:
            continue
        m = docs[p['Device']][1]['META','META']['attributes'] | p
        parts[p['Designator']] = dict(value=m.get('Value') or m.get('Manufacturer Part') or m.get('Name'),
            tolerance=m.get('Tolerance'),pins={})
    physical = []
    for label,n,part,pad in pads(docs,board,attrs):
        r,k = label.split('.',1)
        parts[r]['pins'][k] = n
        x,y = transform(part,pad['centerX'],pad['centerY'])
        physical.append(dict(pin=label,net=n,x_mil=round(x,5),y_mil=round(y,5),side=LABELS[part['layerId']]))
    return parts,physical


def extract(project, fw, variant):
    dest = ROOT/variant/'inputs'
    dest.mkdir(exist_ok=True,parents=True)
    docs,board,attrs = board_data(project)
    parts,physical = read_parts(project, docs, board, attrs)
    stack = {str(json.loads(k)[1]):v for (kind,k),v in board.items() if kind=='LAYER_PHYS' and v['thickness']}
    assert len(stack)==11 and stack['361']['thickness']==stack['365']['thickness']
    meta = dict(project=project.name,sha256=hashlib.sha256(project.read_bytes()).hexdigest(),
                stack=stack,rates=firmware(fw,dest))
    signals = set()
    for p in physical:
        if p['net'].startswith(('SPI1_', 'USART', 'I2C1_', 'I2C2_', 'CO_', 'NO2_', 'SO2_', 'EXTRA_', 'WS302_')):
            signals.add(p['net'])
    for r,pins in [('U11','11 12'),('U6','6 7'),('U26','14 15 16 17'),('U29','1 2 5 6')]:
        signals.update(parts[r]['pins'][k] for k in pins.split())
    # 解析串阻产生的附加网络，包括自动命名的节点。
    for r,p in parts.items():
        if not r.startswith('R'):
            continue
        pins = set(p['pins'].values())
        if pins & signals:
            signals |= {n for n in pins if n.startswith('$')}
    assert '' not in signals
    meta['parts'] = {r:p for r,p in parts.items() if set(p['pins'].values()) & signals}
    dump(dest,'board.json',meta)
    save(dest,'pads.csv',[p for p in physical if p['net'] in signals])
    projection.NETS = tuple(sorted(signals))
    copper = planes(board)
    routes(board,copper,dest)
    lines,vias,widths = [],[],Counter()
    for (kind,key),p in board.items():
        n = p.get('netName')
        if n not in signals:
            continue
        if kind=='VIA':
            vias.append(dict(net=n,id=key,x_mil=p['centerX'],y_mil=p['centerY'],diameter_mil=p['viaDiameter']))
        elif kind=='LINE':
            length=math.hypot(p['endX']-p['startX'],p['endY']-p['startY'])*.0254
            ly,w=p['layerId'],p['width']
            assert ly in (1,2,17), (n,ly)
            widths[n,ly,w] += length
            lines.append(dict(net=n,layer=LABELS[ly],id=key,width_mil=w,mm=round(length,7),
                       start_x_mil=p['startX'],start_y_mil=p['startY'],end_x_mil=p['endX'],end_y_mil=p['endY']))
    save(dest,'lines.csv',lines)
    save(dest,'vias.csv',vias)
    # 外层按孤立微带，L4 夹在 L3 电源铜与 L5 地之间，另列上界近似。
    field = {}
    for w in sorted(set(w for n,ly,w in widths)):
        p=solve(w=w,g=80,side=0,h=stack['361']['thickness'],er=stack['361']['permittivity'])
        field['outer',w]=dict(layer='L1/L6',mil=w,z0=p['z_diff_ohm']/2,ps_mm=p['delay_ps_mm'],pF_m=p['c_odd_pf_m'])
    for w in sorted(set(w for n,ly,w in widths if ly==17)):
        # L4 仅在慢速 I²C 支路上出现。以上方整面参考铜的均匀介质微带近似。
        h=stack['363']['thickness']
        er=stack['363']['permittivity']
        u=(w+stack['17']['thickness'])/h
        z0=120*math.pi/(math.sqrt(er)*(u+1.393+.667*math.log(u+1.444)))
        delay=1e9*math.sqrt(er)/299792458
        field['inner',w]=dict(layer='L4',mil=w,z0=z0,ps_mm=delay,pF_m=delay*1000/z0)
    save(dest,'sections.csv',list(field.values()))
    viamm=.0254*(sum(v['thickness'] for v in stack.values())-stack['1']['thickness'])
    rows=[]
    for n in sorted(signals):
        count=sum(v['net']==n for v in vias)
        pf=.4*count
        delay=viamm*6.8*count
        zsum=length=0.
        for (net,ly,w),mm in widths.items():
            if n!=net: continue
            a=field['inner' if ly==17 else 'outer',w]
            pf+=mm*a['pF_m']/1000
            delay+=mm*a['ps_mm']
            length+=mm
            zsum+=mm*a['z0']
        if not length:
            raise ValueError(n+' 无线段')
        rows.append(dict(net=n,mm=round(length,6),vias=count,cap_pF=round(pf,6),
                        delay_ps=round(delay,6),z0_ohm=round(zsum/length,6)))
    save(dest,'nets.csv',rows)
    print(variant,meta['sha256'],len(signals),'nets',len(lines),'lines',len(vias),'vias',meta['rates'])


if __name__=='__main__':
    project = Path(sys.argv[1]).resolve()
    extract(project,Path(sys.argv[2]).resolve(),sys.argv[3])
