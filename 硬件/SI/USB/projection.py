"""Read the saved EPRO2, project real USB centerlines onto adjacent GND pours."""
from pathlib import Path
import argparse,csv,hashlib,json,math
from collections import defaultdict,Counter
import numpy as np
from shapely.geometry import LineString,Point,Polygon
from shapely import contains_xy,union_all,line_merge
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from section import solve
def key(kind,n):
    return (kind,json.dumps([kind,n],separators=(',',':')))

MM=.0254
LAYERS={1:15,2:18}
LABELS={1:'L1',15:'L2',16:'L3',17:'L4',18:'L5',2:'L6'}
NETS=('USB_1_P','USB_1_N','SPI1_SCK','SPI1_MOSI','SPI1_MISO','SPI1_NS')


def save(out,name,data):
    if not data:
        return
    with (out/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(data[0]))
        w.writeheader()
        w.writerows(data)


def contour(path):
    # POURED coordinate scale and polygon/thick-stroke convention checked in
    # native G1 and G4 Gerber data from the six-layer test import.
    pts=[tuple(path[:2])]
    i=2
    while i<len(path):
        if path[i]=='L':
            i+=1
        if path[i]=='ARC':
            sweep,b,c=path[i+1:i+4]
            x,y=pts[-1]
            inv=.5/math.tan(math.radians(sweep)/2)
            cx=(x+b)/2-(c-y)*inv
            cy=(y+c)/2+(b-x)*inv
            count=max(1,math.ceil(abs(sweep)/.75))
            for n in range(1,count):
                t=math.radians(sweep*n/count)
                pts.append((cx+(x-cx)*math.cos(t)-(y-cy)*math.sin(t),
                            cy+(x-cx)*math.sin(t)+(y-cy)*math.cos(t)))
            i+=2
        pts.append(tuple(path[i:i+2]))
        i+=2
    return np.array(pts)*10


def planes(rows):
    objects=defaultdict(list)
    for (kind,uid),p in rows.items():
        ly=p.get('layerId')
        if kind!='POUR' or p.get('netName')!='GND' or ly not in (15,18,2):
            continue
        k=key('POURED',uid)
        if k not in rows or not rows[k]['pourFill']:
            raise ValueError(f'Unfilled {p["name"]}. Rebuild all pours and save the native project.')
        for fill in rows[k]['pourFill']:
            rings=[contour(path) for path in fill['path']]
            width=10*fill['strokeWidth']
            if not fill['fill']:
                for ring in rings:
                    objects[ly].append(LineString(ring).buffer(width/2))
                continue
            region=Polygon(rings[0],rings[1:])
            if not region.is_valid:
                region=region.buffer(0)
            r=(width or p['pourType']['fineness'])/2
            objects[ly].append(region.buffer(r,quad_segs=24))
    return {n:union_all(parts) for n,parts in objects.items()}


def pieces(shape):
    if shape.is_empty:
        return
    if shape.geom_type=='LineString':
        yield shape
    else:
        for part in getattr(shape,'geoms',[]):
            yield from pieces(part)


def routes(rows,ground,out):
    by=defaultdict(list)
    vias=defaultdict(list)
    for (kind,i),r in rows.items():
        n=r.get('netName')
        if kind=='VIA' and n in NETS+('GND',):
            vias[n].append(((r['centerX'],r['centerY']),r['viaDiameter']/2))
        if kind=='LINE' and n in NETS:
            by[n,r['layerId']].append((i,LineString(((r['startX'],r['startY']),(r['endX'],r['endY']))),r['width']))
    results=[]
    drawings=[]
    near=[]
    detailed=[]
    openings=[]
    for n in NETS:
        # A whole continuous centreline opening is assigned to its own via only
        # when the projection actually touches that via's land. No guessed
        # clearance or circular anti-pad radius is needed.
        balls=union_all([Point(xy).buffer(r,quad_segs=32) for xy,r in vias[n]])
        for (x,y),r in vias[n]:
            distances=sorted((math.dist((x,y),q),q) for q,_ in vias['GND'])
            gap,(gx,gy)=distances[0]
            near.append(dict(net=n,x_mil=x,y_mil=y,nearest_GND_x_mil=gx,nearest_GND_y_mil=gy,
                             center_distance_mm=round(gap*MM,5)))
        for ly,ref in LAYERS.items():
            traces=by.get((n,ly))
            if not traces:
                continue
            total=0.
            missing=[]
            for uid,line,width in traces:
                total+=line.length
                blank=line.difference(ground[ref])
                missing.extend(pieces(blank))
                drawings.append((n,ly,'ref',line))
                detailed.append(dict(net=n,signal=LABELS[ly],ref=LABELS[ref],line_id=uid,
                       width_mil=width,mm=round(line.length*MM,6),uncovered_mm=round(blank.length*MM,6)))
            uncovered=line_merge(union_all(missing))
            classified=defaultdict(list)
            for part in pieces(uncovered):
                kind='via' if balls.intersects(part) else 'other'
                classified[kind].append(part)
            far=union_all(classified['other'])
            for kind in ['via','other']:
                for part in classified[kind]:
                    if part.length<1e-6:
                        continue
                    drawings.append((n,ly,kind,part))
                    a,b=part.coords[0],part.coords[-1]
                    openings.append(dict(net=n,layer=LABELS[ly],class_=kind,length_mm=round(part.length*MM,6),
                        start_x_mil=round(a[0],5),start_y_mil=round(a[1],5),
                        end_x_mil=round(b[0],5),end_y_mil=round(b[1],5)))
            assert abs(sum(z.length for z in missing)-uncovered.length)<.001
            longest=max([p.length for p in pieces(line_merge(far))]+[0])
            results.append(dict(net=n,signal=LABELS[ly],ref=LABELS[ref],total_mm=round(total*MM,6),
                covered_mm=round((total-uncovered.length)*MM,6),
                uncovered_mm=round(uncovered.length*MM,6),
                near_own_via_mm=round((uncovered.length-far.length)*MM,6),
                away_own_via_mm=round(far.length*MM,6),longest_away_mm=round(longest*MM,6),
                coverage_pct=round(100*(1-uncovered.length/total),4)))
    save(out,'projection.csv',results)
    save(out,'segments.csv',detailed)
    save(out,'via_distance.csv',near)
    save(out,'openings.csv',openings)
    return by,drawings,results,near


def pair(by,ground,out):
    arms=[]
    for n in NETS[:2]:
        line=max(by[n,2],key=lambda z:abs(z[1].coords[0][0]-z[1].coords[1][0]))
        x,y,u,v=line[1].bounds
        assert abs(y-v)<1e-5,'Expected horizontal USB reference segment'
        arms.append((x,u,y,line[2]))
    arms.sort(key=lambda x:x[2],reverse=True)
    p,n=arms
    assert p[3]==n[3]
    lo,hi=max(n[0],p[0]),min(n[1],p[1])
    gap=p[2]-n[2]-p[3]
    x=np.arange(lo,hi,2.)
    d=np.arange(.1,50.05,.1)
    side=[]
    for sign,arm in ((1,p),(-1,n)):
        y=arm[2]+sign*(d+arm[3]/2)
        inside=contains_xy(ground[2],x[:,None],y[None,:])
        nearest=np.min(np.where(inside,d,np.inf),axis=1)
        side.append(nearest)
    save(out,'side_gap.csv',[dict(x_mil=t,upper_gap_mil=u,lower_gap_mil=v) for t,u,v in zip(x,*side)])
    return dict(width=p[3],spacing=round(gap,6),parallel_mm=round((hi-lo)*MM,5),
                median_side_mil=[round(float(np.median(m)),2) if np.median(m)<50 else None for m in side])


def field(rows,p,out):
    prepreg=rows[key('LAYER_PHYS',365)]
    er=prepreg['permittivity'] or 4.1
    h=prepreg['thickness']
    copper=rows[key('LAYER_PHYS',2)]['thickness']
    inputs=dict(h=h,er=er,g=p['spacing'])
    run=[]
    for side in (0,4,6,10,20):
        for w in sorted(set((5,5.5,6,6.5,7,p['width']))):
            run.append(dict(model='mask',**solve(w=w,side=side,**inputs)))
    run.append(dict(model='bare',**solve(w=p['width'],t=copper,etch=0,mask_base=0,mask_copper=0,**inputs)))
    for step in (.25,.09):
        run.append(dict(model='mesh',**solve(w=p['width'],side=6,step=step,**inputs)))
    for dk in (3.9,4.3):
        run.append(dict(model='material',**solve(w=p['width'],side=6,**(inputs|dict(er=dk)))))
    save(out,'impedance.csv',run)
    return run


def chart(lines,field,p,out):
    colors={'ref':'#3175A2','via':'#D58B16','other':'#B8352D'}
    tags={'ref':'over GND','via':'opening at signal via','other':'other opening'}
    fig,axes=plt.subplots(1,2,figsize=(11,4.2),layout='constrained')
    for (name,ly),ax in zip([('USB',1),('USB',2)],axes.flat):
        for net,level,kind,line in lines:
            if not net.startswith(name) or ly!=level:
                continue
            x,y=np.array(line.coords).T*MM
            ax.plot(x,y,color=colors[kind],lw=1.8 if kind=='ref' else 3.2,zorder=1 if kind=='ref' else 2)
        title=f'{name}     {LABELS[ly]} projected onto {LABELS[LAYERS[ly]]}'
        ax.set_title(title,loc='left',fontsize=11,weight='bold')
        ax.set(xlabel='Board X (mm)',ylabel='Board Y (mm)')
        ax.grid(alpha=.15)
        ax.margins(.09,.13)
        ax.spines[['top','right']].set_visible(False)
    fig.suptitle('Ground reference along routed tracks    /    top view, independent X and Y scales',fontsize=12,y=1.07)
    axes[0].legend(handles=[Line2D([0],[0],color=colors[k],lw=3,label=tags[k]) for k in tags],
                     ncol=3,frameon=False,loc='lower left',bbox_to_anchor=(0,1.12))
    fig.savefig(out/'projection.png',dpi=180,bbox_inches='tight')
    plt.close(fig)
    fig,ax=plt.subplots(figsize=(8.6,4.1),layout='constrained')
    ax.axhspan(81,99,color='#E5EFE5')
    ax.axhline(90,color='#48744F',ls='--',lw=1)
    for side,c in [(0,'#206EA2'),(6,'#C4492D'),(4,'#967024')]:
        arr=[(r['width_mil'],r['z_diff_ohm']) for r in field if r['model']=='mask' and r['coplanar_gap_mil']==side]
        ax.plot(*zip(*arr),marker='o',color=c,label=f'{side} mil side GND' if side else 'No side GND')
    ax.set(xlabel='Base width (mil)',ylabel='Differential impedance (Ω)',ylim=(76,101))
    ax.set_title(f"USB pair     {p['spacing']:.4f} mil edge spacing, L5 reference",loc='left',weight='bold',fontsize=11)
    ax.grid(alpha=.16)
    ax.legend(loc='upper right',frameon=False,ncol=3,fontsize=9)
    ax.spines[['top','right']].set_visible(False)
    fig.savefig(out/'impedance.png',dpi=170)
    plt.close(fig)



