"""校验输入快照与整板工程、原理图和导出的 PCB 网表。"""
import csv
import hashlib
import json
import sys
from pathlib import Path


def read(path):
    parts = json.loads(path.read_text('utf-8-sig'))['components']
    return {q['props']['Designator']+'.'+k:p['net']
            for q in parts.values() for k,p in q['pinInfoMap'].items()}


folder=Path(sys.argv[1]).resolve()
target=Path(__file__).resolve().parent/sys.argv[2]/'inputs'
board=json.loads((target/'board.json').read_text('utf-8'))
digest=hashlib.sha256((folder/board['project']).read_bytes()).hexdigest()
if board['sha256']!=digest:
    raise ValueError('工程文件与提取记录不匹配')
pcb=read(folder/'PCB/检查/PCB网表.json')
sch=read(folder/'原理图/原理图网表.json')
with (target/'pads.csv').open(encoding='utf-8-sig') as f:
    pins=list(csv.DictReader(f))
for p in pins:
    key=p['pin']
    if p['net']!=pcb[key] or pcb[key]!=sch[key]:
        raise ValueError(key)
    p['pcb_export']=pcb[key]
    p['schematic']=sch[key]
with (target/'verified_pads.csv').open('w',encoding='utf-8-sig',newline='') as f:
    wr=csv.DictWriter(f,fieldnames=pins[0])
    wr.writeheader()
    wr.writerows(pins)
print(digest,len(pins),'pins verified')
