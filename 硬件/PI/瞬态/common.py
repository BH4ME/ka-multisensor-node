from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import re, os, csv, shutil, json, tempfile, subprocess, argparse, hashlib

HERE=Path(__file__).resolve().parent

def arguments():
    p=argparse.ArgumentParser()
    p.add_argument('--work',type=Path,default=HERE)
    p.add_argument('--ltspice',type=Path,default=Path(os.getenv('LTSPICE_EXE','C:/Program Files/ADI/LTspice/LTspice.exe')))
    p.add_argument('--model',type=Path,help='TI TPS63061_TRANS.lib')
    p.add_argument('--jobs',type=int,default=3)
    p.add_argument('--tag',choices=['PM2','v2.8','both'],default='both')
    p.add_argument('--cases',default='',help='List of case ids separated by commas')
    args=p.parse_args()
    if not args.ltspice.is_file():
        args.ltspice=Path(os.environ['TEMP'])/'ka-v2-ltspice/portable/SourceDir/APPDIR/LTspice.exe'
    assert args.ltspice.is_file(),args.ltspice
    args.work.mkdir(parents=True,exist_ok=True)
    return args

def input_data(tag):
    return json.loads((HERE/(tag+'.json')).read_text('utf8'))

def run_case(args,sub,name,deck,after=None):
    dest=HERE/sub
    dest.mkdir(exist_ok=True)
    path=dest/(name+'.cir')
    path.write_text(deck,encoding='ascii')
    with tempfile.TemporaryDirectory(dir=args.work.resolve()) as d:
        temp=Path(d)
        shutil.copyfile(path,temp/path.name)
        if '.include TPS63061_TRANS.lib' in deck:
            assert args.model is not None and hashlib.sha256(args.model.read_bytes()).hexdigest()=='965d1d3e3fb4ba948572f741ac9fa8d065057947edd6d31c5b729aeff46669b6'
            shutil.copyfile(args.model,temp/'TPS63061_TRANS.lib')
        ret=subprocess.run([str(args.ltspice.resolve()),'-b',path.name],cwd=temp,timeout=1800,
                           creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
        content=(temp/(name+'.log')).read_bytes()
        log=content.decode("utf-16" if content.startswith(b'\xff\xfe') else "utf8",errors='replace').replace(str(temp),'.')
        path.with_suffix('.log').write_text(log,encoding='utf8')
        if ret.returncode or 'Total elapsed time:' not in log or 'Measurement failed' in log or 'Simulation Failed' in log:
            raise RuntimeError(name+' '+log[-450:])
        if after:
            after(temp/(name+'.raw'),dest,name)
    measures={m.group(1).lower():float(m.group(2)) for m in re.finditer(r'(?im)^(\w+): .*?=\s*([-+.\deE]+)(?:\s|$)',log)}
    return measures

def save(filename,rows):
    if not rows: return
    with (HERE/filename).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

def wire(label,p,q,mm,width=30,rc=1.,lc=1.,via=0):
    # 35 um copper, mOhm, nH. One return contribution included in the loop estimates.
    r=(.493*mm/(width*.0254)+via*.8)*rc
    l=(mm*.36+via*.8)*lc
    return f'Lw{label} {p} {q} {l:.6g}n Rser={r:.6g}m\n'

def cap(data,ref,node,k,over=None):
    nominal=data["caps"][ref][1]
    c=nominal*(.8 if nominal<=.1 else k) if over is None else over
    esr=30 if nominal<=.1 else 20
    return f'{ref} {node} 0 {c:.7g}u Rser={esr}m Lser=1n\n'

def tp5(data,k,rc=1.,lc=1.,module_nf=10,stack=False):
    s='* R244 load-side to SPS30 branch and four gas positions\n'
    segments=[
        ('5s','tap5','j5',13.81,30,0),
        ('5a','j5','p26',9.16,20,0),('5b','p26','p27',2.286,20,0),('5c','p27','u8',7.712,20,0),
        ('5d','j5','j17',68.25,30,0),('5e','j17','u17',8.622,30,0),
        ('5f','u17','p23',8.387,20,0),('5g','j17','u24',47.734,30,2),
        ('5h','u24','p25',7.893,20,0),('5i','u24','u19',54.969,40,0),
        ('5j','u19','p24',7.185,20,0),('5k','u19','p22',41.18,40,1),
        ('5m','p22','u14',7.489,20,0)]
    for ref,p,q,mm,w,v in segments:
        s+=wire(ref,p,q,mm,w,rc*(35/15.2 if stack and ref in ['5i','5k'] else 1.),lc,v)
    for i in range(22,28):
        s+=cap(data,'C'+str(i),'p'+str(i),k)
    for j in [8,14,17,19,24]:
        s+=f'Cx{j} u{j} 0 {module_nf}n Rser=80m Lser=1.5n\n'
    s+='R213 tap5 cmp5 1960\nR214 cmp5 0 232\n'
    return s
