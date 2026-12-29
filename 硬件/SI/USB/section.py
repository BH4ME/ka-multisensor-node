"""Symmetric edge-coupled 2-D quasi-static FEM cross section in mil.

Odd-mode half model: zero potential at pair symmetry, 1 V at the trace.
The copper sidewall tapers linearly. A uniform sheet and a cap over each
conductor approximate the solder mask; no thickness data are inferred from Gerber.
"""
from math import ceil,sqrt
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve


def axis(points,step):
    nodes=set(points)
    for a,b in zip(points,points[1:]):
        if b-a<14:
            nodes.update(np.linspace(a,b,ceil((b-a)/step)+1))
        else:
            d=step
            while a+d<b-step/2:
                nodes.add(a+d)
                d=1.18*d+step
    return np.array(sorted(nodes))


def solve(w=6,g=5.9843,h=3.913386,side=0,er=4.1,t=1.6,etch=.7,
          mask_base=1.2,mask_copper=.6,step=.16):
    # Stretch the grid in the dielectric and air regions away from the conductor.
    xa=g/2
    xb=xa+w
    xc=xb+side
    domain=100.
    xp=[0,xa,xb]+([xc] if side else [])+[domain]
    yp=sorted(set([-h,0,mask_base,t,t+mask_copper,domain]))
    x=axis(xp,step)
    y=axis(yp,step)
    xx,yy=np.meshgrid(x,y)
    # Map two trace sidewalls and optional coplanar GND to trapezoids.
    slope=np.interp(x,xp,[0,etch/2,-etch/2]+([etch/2] if side else [])+[0])
    metal=(yy>=0)&(yy<=t)
    track=metal&(xx>=xa)&(xx<=xb)
    ground=metal&(xx>=xc) if side else np.zeros_like(metal)
    boundary=(xx==0)|(xx==domain)|(yy==domain)|(yy==-h)|track|ground
    xx+=np.minimum(1,np.maximum(0,yy/t))*slope[None,:]
    count=xx.size
    ids=np.arange(count).reshape(xx.shape)
    a,b,c,d=[r.ravel() for r in (ids[:-1,:-1],ids[:-1,1:],ids[1:,1:],ids[1:,:-1])]
    tri=np.stack((np.r_[a,a],np.r_[b,c],np.r_[c,d]),axis=1)
    xv,yv=xx.ravel()[tri],yy.ravel()[tri]
    cx,cy=xv.mean(axis=1),yv.mean(axis=1)
    coated=(cx>xa+etch/2)&(cx<xb-etch/2)
    if side:
        coated|=cx>xc+etch/2
    film=(cy<mask_base)|((cy>t)&(cy<t+mask_copper)&coated)
    eps=np.where(cy<0,er,np.where(film,3.8,1.))
    B=np.roll(yv,-1,axis=1)-np.roll(yv,1,axis=1)
    C=np.roll(xv,1,axis=1)-np.roll(xv,-1,axis=1)
    area2=np.sum(xv*B,axis=1)
    assert np.min(area2)>0
    stiffness=(B[:,:,None]*B[:,None,:]+C[:,:,None]*C[:,None,:])/(2*area2[:,None,None])
    row,col=np.repeat(tri,3,axis=1),np.tile(tri,(1,3))
    def cap(material):
        matrix=coo_matrix(((stiffness*material[:,None,None]).ravel(),
                           (row.ravel(),col.ravel())),shape=(count,count)).tocsr()
        free=~boundary.ravel()
        phi=track.astype(float).ravel()
        phi[free]=spsolve(matrix[free,:][:,free],-(matrix@phi)[free])
        return 8.8541878128e-12*(phi@(matrix@phi))
    c=cap(eps)
    ca=cap(np.ones_like(eps))
    return dict(width_mil=w,gap_mil=g,h_mil=h,coplanar_gap_mil=side,er=er,
                copper_mil=t,etch_mil=etch,mask_mil=mask_base,top_mask_mil=mask_copper,
                step_mil=step,nodes=count,c_odd_pf_m=c*1e12,c_air_pf_m=ca*1e12,
                effective_er=c/ca,z_diff_ohm=2/(299792458*sqrt(c*ca)),
                delay_ps_mm=sqrt(c/ca)*1e9/299792458)


if __name__=='__main__':
    for opts in ({},{'side':6},{'side':20},{'t':1.378,'etch':0,'mask_base':0,'mask_copper':0},
                 {'step':.09},{'step':.25},{'w':5.5},{'w':6.5}):
        r=solve(**opts)
        print(opts,r['nodes'],r['z_diff_ohm'])
