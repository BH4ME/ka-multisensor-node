"""从 EasyEDA Pro 的本地工程读取线路、已生成的实铜和焊盘。长度单位为 mm。"""
import json,hashlib,math
from pathlib import Path
from collections import defaultdict
import numpy as np
import shapely as sh
from shapely.geometry import Polygon,box,Point,LineString
from shapely.affinity import rotate,scale,translate
import epro

here=Path(__file__).resolve().parent
import os
src=Path(os.environ['KA_BOARD']).resolve()
model=os.environ['KA_LABEL']
assert model in ('PM2','v2.8')
sha=hashlib.sha256(src.read_bytes()).hexdigest()
if model=='PM2':
    assert sha=='2543adaed36cc1e7bf0c63e6005aea49afe6ddbd2756cbc143b641601ec230d0'
mil=.0254
layers=[1,15,16,17,18,2]
docs,board,attrs=epro.board_data(src)
stack={json.loads(i)[1]:v['thickness']*mil for (t,i),v in board.items() if t=='LAYER_PHYS'}
depth=np.cumsum([0]+[stack[a]/2+stack[b]+stack[c]/2 for a,b,c in ((1,361,15),(15,362,16),(16,363,17),(17,364,18),(18,365,2))])
films={json.loads(i)[1]:p['pourFill'] for (t,i),p in board.items() if t=='POURED'}

assert set(films)=={i for (t,i) in board if t=='POUR'} and all(films.values())
assert all(not obj.get('unusedInnerLayers') for (t,i),obj in board.items() if t=='VIA')
assert not any(t in ('ARC','SLOT','HOLE','PAD') for t,i in board)

def rounded(x,y,w,h,r):
    r=min(w/2,h/2,r)
    if not r:return box(x,y,x+w,y+h)
    if min(w,h)==2*r:
        if w==h:return Point(x+r,y+r).buffer(r,quad_segs=10)
        return LineString([(x+r,y+r),(x+w-r,y+h-r)]).buffer(r,quad_segs=10)
    return box(x+r,y+r,x+w-r,y+h-r).buffer(r,quad_segs=10)

def path(p,closed=True):
    if p[0]=='R':
        _,x,y,w,h,a,r=p
        return rotate(rounded(x,y-h,w,h,r),a,origin=(x,y))
    if p[0]=='CIRCLE':return Point(*p[1:3]).buffer(p[3],quad_segs=12)
    pts=[p[:2]];i=2
    while i<len(p):
        if p[i]=='L':i+=1;continue
        if p[i]=='ARC':
            x,y=pts[-1];a,u,v=p[i+1:i+4];i+=4
            theta=math.radians(a)
            if abs(theta)>.000001:
                f=.5/math.tan(theta/2)
                cx=(x+u)*.5-(v-y)*f;cy=(y+v)*.5+(u-x)*f
                steps=math.ceil(abs(a)/7.5)
                for j in range(1,steps):
                    ca=math.cos(theta*j/steps);sa=math.sin(theta*j/steps)
                    pts.append((cx+(x-cx)*ca-(y-cy)*sa,cy+(y-cy)*ca+(x-cx)*sa))
            pts.append((u,v))
        else:pts.append(p[i:i+2]);i+=2
    if closed:return Polygon(pts).buffer(0)
    return LineString(pts)

def shape(part,pad,drill=False):
    obj=pad['hole'] if drill else pad['defaultPad']
    if obj.get('padType')=='POLYGON':
        geo=path(obj['path'])
    else:
        x=pad['centerX'];y=pad['centerY']
        w=obj['width'];h=obj['height']
        deg=pad['padAngle']or 0
        if drill:deg+=pad.get('relativeAngle')or 0
        else:x+=pad.get('padOffsetX')or 0;y+=pad.get('padOffsetY')or 0
        kind=obj['holeType']if drill else obj['padType']
        if kind in ('ELLIPSE','ROUND'):geo=scale(Point(x,y).buffer(.5,quad_segs=12),w,h,origin=(x,y))
        else:geo=rounded(x-w/2,y-h/2,w,h,obj.get('radius',0)if kind=='RECT'else min(w,h)/2)
        geo=rotate(geo,deg,origin=(x,y))
    if part['layerId']==2:geo=scale(geo,1,-1,origin=(0,0))
    geo=translate(rotate(geo,part['angle'],origin=(0,0)),part['x'],part['y'])
    return scale(geo,mil,mil,origin=(0,0))
def compound(ps):
    if not isinstance(ps[0],list):return path(ps)
    rings=[path(p)for p in ps]
    return sh.symmetric_difference_all(rings)
pads={}
walls=defaultdict(list)
shapes=defaultdict(list)
padnet={}
counts=defaultdict(int)
for ref,net,part,pad in epro.pads(docs,board,attrs):
    pt=shape(part,pad)
    l=part['layerId']
    if ref in pads:ref=ref+'_'+str(counts[ref])
    lay=layers if pad['layerId']==12 else [l]
    counts[ref.split('_')[0]]+=1
    for c in lay:shapes[net,c].append(pt)
    pads[ref]=(l,pt)
    padnet[ref]=net
    if (pad.get('hole')or{}).get('width',0):
        hole=shape(part,pad,True)
        walls[net].append((ref,hole))
for (t,i),v in board.items():
    n=v.get('netName','')
    if t=='LINE':
        p=LineString([(v['startX']*mil,v['startY']*mil),(v['endX']*mil,v['endY']*mil)])
        shapes[n,v['layerId']].append(p.buffer(v['width']*mil/2,quad_segs=8))
    if t=='VIA':
        p=Point(v['centerX']*mil,v['centerY']*mil)
        ps=p.buffer(v['viaDiameter']*mil/2,quad_segs=10)
        for l in layers:shapes[n,l].append(ps)
        walls[n].append((i,p.buffer(v['holeDiameter']*mil/2,quad_segs=6)))
    if t=='FILL':
        shapes[n,v['layerId']].append(scale(compound(v['path']),mil,mil,origin=(0,0)))
# 四个封装内导热孔在 U21 的 EFUSE_RTN 裸露焊盘上，不在供电或公共地求解域。
def geometry(net,layer,tol=.002):
    pieces=shapes[net,layer].copy()
    for (t,i),v in board.items():
        if t!='POUR'or v['layerId']!=layer or v['netName']!=net:continue
        for region in films[i]:
            w=region['strokeWidth']
            if region['fill']:
                p=compound(region['path'])
                # 制造数据里 G36 区域另有 8 mil 边界描边。
                p=p.buffer(v['pourType']['fineness']/20,quad_segs=6)
            else:
                p=sh.union_all([path(q,False).buffer(w/2,quad_segs=6)for q in region['path']])
            # 已铺铜的轮廓坐标和热焊盘辐条宽度为 10 mil 单位。
            pieces.append(scale(p,10*mil,10*mil,origin=(0,0)))
    if not pieces:return Polygon()
    g=sh.union_all(pieces,grid_size=.0001)
    return sh.simplify(g,tol).buffer(0)

