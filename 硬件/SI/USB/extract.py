"""Extract line, via, stack, component and copper-reference data without saving the PCB."""
from pathlib import Path
from collections import Counter
import csv, hashlib, json, math, sys
import numpy as np
from shapely import contains_xy
from shapely.geometry import LineString,Polygon
from epro import board_data, pads
from usb_path import check

ROOT=Path(__file__).resolve().parent
INPUT=ROOT/'inputs'
INPUT.mkdir(exist_ok=True)
SIGNALS=['USB_1_P','USB_1_N']
def save(path,rows):
    with path.open('w',encoding='utf-8-sig',newline='') as stream:
        w=csv.DictWriter(stream,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


from projection import planes,routes,pair,field,chart
import projection
projection.NETS=tuple(SIGNALS)


def layout(rows):
    widths=Counter()
    vias=Counter()
    for (k,uid),l in rows.items():
        n=l.get('netName')
        if n not in SIGNALS:
            continue
        if k=='VIA':
            vias[n]+=1
        if k!='LINE':
            continue
        ly=l['layerId']
        assert ly in (1,2)
        a,b=(l['startX'],l['startY']),(l['endX'],l['endY'])
        widths[n,ly,l['width']]+=math.dist(a,b)*.0254
    table=[dict(net=n,layer='L1' if ly==1 else 'L6',width_mil=w,length_mm=round(v,8),vias_whole_net=vias[n])
           for (n,ly,w),v in sorted(widths.items())]
    save(INPUT/'nets.csv',table)
    ground=planes(rows)
    by,drawings,stats,near=routes(rows,ground,INPUT)
    p=pair(by,ground,INPUT)
    sweep=field(rows,p,INPUT)
    chart(drawings,sweep,p,INPUT)
    return p


def main(project):
    docs,board,attrs=board_data(project)
    check(project,INPUT)
    result={'board':project.name,'sha256':hashlib.sha256(project.read_bytes()).hexdigest()}
    result['stack']={json.loads(i)[1]:v for (k,i),v in board.items() if k=='LAYER_PHYS' and v['thickness']}
    assert set(result['stack'])=={1,361,15,362,16,363,17,364,18,365,2}
    result['profile']=board['PREFERENCE','PREFERENCE']['preferenceConfig']
    folder=project.parent/"PCB"/"检查"
    if folder.exists():
        with (folder/'焊盘逐项对照.csv').open(encoding='utf-8-sig') as f:
            pins=[r for r in csv.DictReader(f) if r['native_net'] in SIGNALS]
        assert all(r['native_net']==r['exported_net']==r['schematic_net'] for r in pins)
        assert json.loads((folder/'PCB检查.json').read_text(encoding='utf-8-sig'))['sha256']==result['sha256']
        result['checked_pads']=len(pins)
        save(INPUT/'verified_pins.csv',pins)
    result['pair']=layout(board)
    parts={}
    for m in attrs.values():
        ref=m.get('Designator')
        if ref not in ['USB2','U4','U30','U26']:
            continue
        meta=docs[m['Device']][1]['META','META']['attributes']|m
        parts[ref]=dict(value=meta.get('Value') or meta.get('Manufacturer Part') or meta.get('Name'),pins={})
    for label,net,part,pad in pads(docs,board,attrs):
        ref,pin=label.split('.',1)
        if ref in parts and net:
            parts[ref]['pins'][pin]=net
    result['parts']=parts
    (INPUT/'board.json').write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf-8')
    print(project.name,result['sha256'],result['pair'])


if __name__=='__main__':
    main(Path(sys.argv[1]))
