"""Read the saved EPRO2, project real signal centerlines onto adjacent GND pours."""
from pathlib import Path
import csv,json,math
from collections import defaultdict,Counter
import numpy as np
from shapely.geometry import LineString,Point,Polygon
from shapely import contains_xy,union_all,line_merge
def key(kind,n):
    return (kind,json.dumps([kind,n],separators=(',',':')))

MM=.0254
LAYERS={1:15,2:18,17:18}
LABELS={1:'L1',15:'L2',16:'L3',17:'L4',18:'L5',2:'L6'}
NETS=()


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


