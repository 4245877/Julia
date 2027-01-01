"""Locate individual triangle pairs near the increases in p33 and finger contacts."""
from pathlib import Path
import sys
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent))
from contacts import setup, geometry, evaluated, views, tree, pairs, crossing, emit


def inspect(work,tag):
    body,_=setup()
    tri,mat=geometry(body)
    h,k=tri[mat==3],tri[mat==0]
    ref=np.load(work/'original.npz')
    w,names=ref['w'],ref['names']
    paths=[('samples','shiftL')]
    for group,series,ts in [('cycles','calmR',[609,610,611,612,613,1356,1358,1992]),
                            ('holdout','shortR',[815,816,817,818,819,1152,1992]),
                            ('cycles','wristR',[480,738,739,740,885,888,1229,1488,1992]),
                            ('cycles','relaxR',[314,480,672,1654,1992])]:
        paths.extend((group,series+'_'+str(t)) for t in ts)
    with (work/f'folds{tag}.csv').open('x',newline='') as fp:
        for group,key in paths:
            views.julia_pose(work/(group+tag)/(key+'.txt'))
            p=evaluated(body)
            pts=(p*.001).astype('f4').tolist()
            skirt=tree(pts,h)
            for name,f,other in [('p33',h,skirt),('p03',k,tree(pts,k))]:
                hits=pairs(other,skirt,f,h)
                a,b=f[hits[:,0]],h[hits[:,1]]
                planes=np.minimum(crossing(p[a],p[b]),crossing(p[b],p[a]))
                for i,((u,v),pos) in enumerate(zip(hits,p[a].mean(1))):
                    emit(fp,dict(pose=key,pair=name,i=u,j=v,x=round(pos[0],2),y=round(pos[1],2),
                                 z=round(pos[2],2),local_mm=round(planes[i],4),dominant=names[w[a[i]].sum(0).argmax()]))


if __name__=='__main__':
    work,tag=sys.argv[sys.argv.index('--')+1:]
    inspect(Path(work),tag)
