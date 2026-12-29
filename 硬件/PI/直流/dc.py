"""六层 PCB 直流导电有限元。入口为 复算.py。"""
import os,sys,csv,time,math,json
from collections import defaultdict
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
from geometry import *
from ports import pairs
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.sparse.linalg import splu
import triangle as tri

# 20 °C 铜电阻率，单位 mΩ·mm。孔壁按假设厚度 20 µm。
rho=1/58
plating=.020
fine='--fine'in sys.argv
tol=.0015 if fine else .004
ratio=float(os.environ.get('KA_RATIO','0.64'))
assert ratio in (.4,.64,.85)
out=here/model/(('fine' if fine else 'base') if ratio==.64 else f'pad{int(ratio*100)}')
def csvout(dest,fields,items):
    with dest.open('w',encoding='utf-8-sig',newline='')as f:
        w=csv.writer(f);w.writerow(fields);w.writerows(items)

def mesh(poly,ports,maxarea):
    # 以多边形内环作为电极，保留铜面所有避空。网格细化时继承电极编号。
    vs=[];segs=[];holes=[];marks=[]
    for j,ring in enumerate([poly.exterior,*poly.interiors]):
        edge=list(ring.coords)[:-1]
        start=len(vs);nr=len(edge)
        vs.extend(edge);segs.extend([(start+i,start+(i+1)%nr)for i in range(nr)])
        marker=1
        if j:
            void=Polygon(ring)
            h=void.representative_point()
            holes.append(h.coords[0])
            if ports:
                idx=ports[0].query(h,predicate='within')
                if len(idx):marker=ports[1][idx[0]]+2
        marks.extend([marker]*nr)
    if len(set(marks)-{1})<2:return
    geom=dict(vertices=vs,segments=segs,segment_markers=np.array(marks,np.int32)[:,None])
    if holes:geom['holes']=holes
    m=tri.triangulate(geom,'pq24a%.6fQ'%maxarea)
    return m['vertices'],m['triangles'],m['vertex_markers'].ravel()

def local_matrix(p,thickness):
    side=np.roll(p,1,axis=1)-np.roll(p,-1,axis=1)
    area2=abs(side[:,0,0]*side[:,1,1]-side[:,0,1]*side[:,1,0])
    assert min(area2)>0
    # 一次三角形形函数梯度，矩阵按铜厚/电阻率加权。
    return (thickness/rho)*np.einsum('nik,njk->nij',side,side)/(2*area2[:,None,None])

def assemble(name,refs):
    # 同一孔在每层铜环上各设一个电位，孔壁段用相邻铜层中面间距计算。
    indices={};n=0
    def idx(k):
        nonlocal n
        if k not in indices:indices[k]=n;n+=1
        return indices[k]
    rr,cc,dd=[],[],[]
    parts=[];tabs={};ntr=0
    for r,g in walls[name]:
        for l in layers:idx((l,r))
        for j,(l,ll)in enumerate(zip(layers,layers[1:])):
            u,v=idx((l,r)),idx((ll,r))
            cond=g.length*plating/(rho*(depth[j+1]-depth[j]))
            rr.extend([u,u,v,v]);cc.extend([u,v,u,v]);dd.extend([cond,-cond,-cond,cond])
    links=[(np.array(rr),np.array(cc),np.array(dd))]if rr else []
    for r in refs:tabs[r]=idx((pads[r][0],r))
    for l in layers:
        g=geometry(name,l,tol)
        contacts=walls[name].copy()
        for r in refs:
            if (l,r)not in indices or any(a==r for a,_ in walls[name]):continue
            p=pads[r][1];q=p.centroid
            if not p.contains(q):q=p.representative_point()
            rad=(ratio if r.split(".")[0] in ("R243","R244","R245","R11","R232") else .64)*q.distance(p.boundary)
            for _,disk in walls[name]:
                if q.distance(disk)<rad+.01:rad=min(rad,q.distance(disk)-.012)
            if rad<=.003:raise ValueError(('contact',name,r,rad))
            contacts.append((r,q.buffer(rad,quad_segs=6)))
        if len(contacts)<2:continue
        holes=[d for _,d in contacts]
        lookup=(sh.STRtree(holes),[indices[l,r]for r,_ in contacts])
        g=sh.difference(g,sh.union_all(holes),grid_size=.0002)
        cap=(.95 if name=='GND'else .22)*(.25 if fine else 1.)
        for poly in sh.get_parts(g):
            if poly.geom_type!='Polygon'or not poly.interiors or poly.area<.002:continue
            result=mesh(poly,lookup,cap)
            if not result:continue
            verts,cells,markers=result
            ntr+=len(cells)
            loc=markers.astype(np.int64)-2
            free=loc<0
            loc[free]=np.arange(n,n+sum(free));n+=sum(free)
            K=local_matrix(verts[cells],stack[l])
            ix=loc[cells]
            links.append((ix.repeat(3,axis=1).ravel(),np.tile(ix,3).ravel(),K.ravel()))
            parts.append((l,verts,cells,loc))
    if not links:raise ArithmeticError(name)
    I,J,D=[np.concatenate(x)for x in zip(*links)]
    M=coo_matrix((D,(I,J)),shape=(n,n)).tocsc();M.eliminate_zeros()
    cnt,labels=connected_components(M,directed=False)
    pins=list(tabs.values())
    if len(set(labels[pins]))!=1:
        raise ArithmeticError((name,{r:int(labels[i])for r,i in tabs.items()}))
    labels=labels==labels[pins[0]]
    labels[pins[0]]=False
    return M,labels,np.array(pins),parts,ntr

def factor(M):
    # 可选的对称正定解法，供大面积地层交叉核算。
    if not fine and '--chol' not in sys.argv:
        return splu(M,permc_spec='MMD_AT_PLUS_A',diag_pivot_thresh=0)
    from cvxopt import spmatrix, matrix, cholmod
    A=M.tocoo()
    B=spmatrix(A.data,A.row.astype('int64'),A.col.astype('int64'),size=M.shape)
    F=cholmod.symbolic(B)
    cholmod.numeric(B,F)
    class Chol:
        def solve(self,i):
            q=matrix(i)
            cholmod.solve(F,q)
            return np.asarray(q).ravel()
    return Chol()

def solve(name,refs,routes):
    start=time.time()
    mat,mask,pins,parts,ntr=assemble(name,refs)
    M=mat[mask][:,mask]
    lut=np.cumsum(mask)-1
    print('system',name,M.shape[0],round(time.time()-start,2),flush=True)
    lu=factor(M)
    Z=np.zeros((len(refs),len(refs)))
    err=0
    for j,k in enumerate(pins[1:],1):
        i=np.zeros(M.shape[0]);i[lut[k]]=1
        v=lu.solve(i)
        Z[1:,j]=v[lut[pins[1:]]]
        err=max(err,max(abs(M@v-i)))
    assert err<1e-5
    assert np.max(abs(Z-Z.T))<.00005
    def unit(src,dst):
        nodes=[refs.index(x)for x in (src+'+'+dst).split('+')]
        a=len(src.split('+'))
        P=np.zeros((len(refs),len(nodes)));P[nodes,np.arange(len(nodes))]=1
        # 同一端如有多个电极，短接后强制该端总电流为 1 A。
        H=np.zeros((len(nodes),2));H[:a,0]=1;H[a:,1]=1
        eq=np.block([[P.T@Z@P,-H],[H.T,np.zeros((2,2))]])
        val=np.linalg.solve(eq,[0.]*len(nodes)+[1.,-1.])
        return P@val[:-2]
    rows=[]
    for a,b in routes:
        q=unit(a,b);R=float(q@Z@q)
        assert R>0
        rows.append([a,b,round(R,7),round(R*1.1572,7),name])
    # 保存端口阻抗矩阵，便于计算共用铜段的互阻、并发压降与 I²R。
    report=dict(net=name,ports=refs,Z_mohm=Z.tolist(),nodes=int(mask.sum()+1),triangles=ntr,
                residual_A=float(err),pairs=len(rows),seconds=round(time.time()-start,3))
    print(name,report['nodes'],ntr,report['seconds'],rows[0][:3],flush=True)
    return rows,report

if __name__=='__main__':
    out.mkdir(exist_ok=True,parents=True)
    nets=defaultdict(list);reports=[];results=[]
    for a,b in pairs:
        n=padnet[a.split('+')[0]]
        assert all(padnet[r]==n for r in (a+'+'+b).split('+'))
        nets[n].append((a,b))
    for name,routes in nets.items():
        refs=list(dict.fromkeys(r for a,b in routes for r in (a+'+'+b).split('+')))
        try:
            rows,report=solve(name,refs,routes);reports.append(report);results.extend(rows)
        except Exception as exc:
            raise RuntimeError(f'网络 {name} 端口未能全部求解') from exc
    csvout(out/'resistance.csv',['src','dst','R20_mohm','R60_mohm','net'],results)
    (out/'ports.json').write_text(json.dumps(reports,ensure_ascii=False,indent=1),'utf8')
    assert len(results)==len(pairs)
    info=dict(board=src.name, SHA256=sha, stack_mm=[stack[k] for k in layers],depth_mm=list(depth),via_wall_mm=plating,polygon_tol_mm=tol,
              counts={k:sum(1 for (typ,uid) in board if k==typ) for k in ('POUR','POURED','VIA','LINE','FILL','COMPONENT')},
              electrode_fraction=ratio,mesh_nodes=sum(z['nodes'] for z in reports),mesh_triangles=sum(z['triangles'] for z in reports),nets=len(reports),ports=sum(len(z['ports']) for z in reports),
              pairs=len(results),residual_A=max(z['residual_A'] for z in reports))
    (out/'manifest.json').write_text(json.dumps(info,ensure_ascii=False,indent=2),'utf8')

