"""从展开的工程重算。默认对 v2.8，旧工程可用 --label PM2 --board ... --net ... 指定。"""
import os,sys,subprocess,argparse
from pathlib import Path
here=Path(__file__).resolve().parent
ap=argparse.ArgumentParser()
ap.add_argument('--label',choices=('PM2','v2.8'),default='v2.8')
ap.add_argument('--board',type=Path)
ap.add_argument('--net',type=Path)
ap.add_argument('--reuse',action='store_true',help='复用已保存的同一工程网格结果，仅重算工况')
args=ap.parse_args()
root=here.parents[1] if args.label=='v2.8' else here.parents[1]/'基线'/'KA_2S_PM2'
board=args.board or root/('KA_v2.8.epro2' if args.label=='v2.8' else 'KA_2S_PM2.epro2')
net=args.net or root/'原理图/原理图网表.json'
os.environ.update(KA_LABEL=args.label,KA_BOARD=str(board.resolve()),KA_NET=str(net.resolve()))
def call(file,*opts):
    subprocess.run([sys.executable,'-B','-X','utf8',str(here/file),*opts],check=True)
if args.reuse:
    import hashlib,json
    digest=hashlib.sha256(board.read_bytes()).hexdigest()
    for tag in ('base','fine','pad40','pad85'):
        data=json.loads((here/args.label/tag/'manifest.json').read_text('utf8'))
        assert data['SHA256']==digest and data['electrode_fraction']=={'pad40':.40,'pad85':.85}.get(tag,.64)
else:
    for value,mode in [(.64,'--fine'),(.64,'--chol'),(.4,'--fine'),(.85,'--fine')]:
        os.environ['KA_RATIO']=str(value)
        call('dc.py',mode)
call('system_dc.py')
call('checks.py')
