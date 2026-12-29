"""从原理图导出、PCB 焊盘和 EPRU 记录提取电容清单及电源线段。"""
from pathlib import Path
from zipfile import ZipFile
import argparse, csv, json, math, hashlib, re

here = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument("tag",choices=["PM2","v2.8"])
parser.add_argument("project", type=Path)
args = parser.parse_args()
board = args.project
sch = board/"原理图"/"原理图网表.json"
pads = board/"PCB"/"检查"/"焊盘逐项对照.csv"
project = board / ("KA_v2.8.epro2" if args.tag == "v2.8" else "KA_2S_PM2.epro2")
sha = lambda file: hashlib.sha256(file.read_bytes()).hexdigest()
values = json.loads(sch.read_text("utf-8-sig"))["components"].values()
parts = {p["props"]["Designator"]: p for p in values}
nets = {r:{str(n):pin["net"] for n,pin in v["pinInfoMap"].items()} for r,v in parts.items()}
points = {}
if pads.is_file():
    with pads.open(encoding="utf-8-sig") as fp:
        for row in csv.DictReader(fp):
            points[row["pin"]] = [float(row[key]) for key in ("x_mil","y_mil")]
rails = {"SYS_PMIC","3.3_MCU_VSYS","3.3_MCU_VSYS_1","5V_SENSOR_1","3.3V_SENSOR_1",
         "5V_SENSOR_2","3.3V_SENSOR_3","PM1_SRC","PM2_SRC","PM3_SRC","5V_AON"}
for item,pin in (("U20","6"),("U41","6"),("U42","6"),("U48","3"),("U49","3"),
                 ("U50","3"),("U51","3"),("U52","3"),("U54","3")):
    rails.add(nets[item][pin])
components = {}
for r in sorted(parts):
    if not rails.intersection(nets[r].values()) and r not in ["R214","R216","R218","R219","R226","R221","R23","R40","R42","L21"]:
        continue
    p=parts[r]["props"]
    components[r] = dict(value=p.get("Value"),part=p.get("Manufacturer Part"),
                         nets=nets[r],xy_mil={k:points.get(r+"."+k) for k in nets[r] if nets[r][k] in rails})
caps = {}
for r,p in components.items():
    if not re.fullmatch(r"C[0-9]+",r) or "GND" not in p["nets"].values():
        continue
    net=next(v for v in p["nets"].values() if v in rails)
    m=re.fullmatch(r"([.0-9]+)([nuµμ])F",p["value"])
    if m is None:
        raise ValueError((r,p["value"]))
    caps[r]=[net,float(m.group(1))*(.001 if m.group(2)=="n" else 1)]
pcb = board/"PCB"/"检查"/"PCB网表.json"
if pcb.is_file():
    native = json.loads(pcb.read_text("utf-8-sig"))["components"].values()
    items = {part["props"]["Designator"]:part for part in native}
    for r in [*caps,"R244","R243","R245","U61","U53","U49","U54","U47","U51","U52","U48","U41","U20","U42","U46"]:
        assert items[r]["props"].get("Value")==components[r]["value"],r
        board_pins={k:v["net"] for k,v in items[r]["pinInfoMap"].items()}
        assert all(v==board_pins[k] for k,v in components[r]["nets"].items() if v),r
rows=[]
if project.is_file():
    with ZipFile(project) as z:
        records=z.read(next(n for n in z.namelist() if n.endswith(".epru"))).decode("utf-8")
    for line in records.splitlines():
        if not line.startswith('{"type":"LINE"'):
            continue
        head,body=line.split("||",1)
        if not body.strip("|"):continue
        body=body.rstrip("|")
        d=json.loads(body)
        if d.get("netName") not in rails:
            continue
        length=math.hypot(d["startX"]-d["endX"],d["startY"]-d["endY"])*.0254
        rows.append([json.loads(head)["id"],d["netName"],d["layerId"],d["width"],d["startX"],d["startY"],d["endX"],d["endY"],round(length,6)])
    with (here/(args.tag+"_lines.csv")).open("w", encoding="utf-8-sig",newline="") as fp:
        out=csv.writer(fp)
        out.writerow("id net layer width_mil x1_mil y1_mil x2_mil y2_mil mm".split())
        out.writerows(rows)
data=dict(sha256={file.name:sha(file) for file in [project,sch,pads,pcb] if file.is_file()},caps=caps,components=components)
(here/(args.tag+".json")).write_text(json.dumps(data,ensure_ascii=False,indent=1),encoding='utf8')
print(len(caps),"capacitors",len(rows),"line segments")
for n in sorted(rails):
    print(n,round(sum(v[1] for v in caps.values() if v[0]==n),4),"uF", " ".join(k for k,v in caps.items() if v[0]==n))
