"""Measure transverse skin distances from bind centers. Other digits can share an envelope."""
from handmesh import Mesh, unit
from measure import write
import numpy as np


def pivots(m,s,tag):
    p=m.hand('bind',s)
    f=m.tri[m.side[m.tri[:,0]]==s]
    a,b,c=p[f].transpose(1,0,2)
    e,h=b-a,c-a

    def first(o,d):
        cross=np.cross(d,h)
        det=(e*cross).sum(1)
        ok=np.abs(det)>1.e-9
        inv=1/np.where(ok,det,1.)
        diff=o-a
        q=np.cross(diff,e)
        u=(diff*cross).sum(1)*inv
        v=(q@d)*inv
        distance=(q*h).sum(1)*inv
        ids=np.flatnonzero(ok&(u>=0)&(v>=0)&(u+v<=1)&(distance>0))
        i=ids[np.argmin(distance[ids])]
        return distance[i],det[i]<0

    out=[]
    for i in range(16):
        k=15*s+i if i<15 else 30+s
        o=m.local(m.heads[k],s)
        if i==15:
            o=o*.4+.6*m.local(m.ends[k],s)
        d=unit(m.local(m.ends[k],s)-o)
        side=unit(np.cross(d,[0,0,1]))
        normal=unit(np.cross(side,d))
        pairs=[first(o,v) for v in [side,-side,normal,-normal]]
        r,l,u,bottom=[pair[0] for pair in pairs]
        # Mirrored bases have opposite parity.
        out.append(dict(model=tag,side='LR'[s],joint=m.names[k] if i<15 else 'hand_60pct',
                    radial=o[0],distal=o[1],palmar=o[2],axis_x=d[0],axis_y=d[1],axis_z=d[2],
                    plus_side=r,minus_side=l,plus_pad=u,minus_pad=bottom,
                    midpoint_offset_mm=np.hypot(r-l,u-bottom)/2,outward_hits=sum(sign==bool(s) for _,sign in pairs)))
    return out


def measure(work):
    rows=[]
    for tag,folder in [('B','B'),('A','final')]:
        m=Mesh(work/folder)
        for s in (0,1):
            rows.extend(pivots(m,s,tag))
    write(work/'centers.csv',rows)


if __name__=='__main__':
    import sys
    from pathlib import Path
    measure(Path(sys.argv[1]))
