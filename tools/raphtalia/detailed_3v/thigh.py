"""Check the interior of the existing 540–680 mm thigh bands, including edge pairs."""
from pathlib import Path
import sys
import bpy
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from contacts import setup, geometry, evaluated, emit, views
from arms import clearance

def main(work,tag):
    obj,arm=setup()
    tri,mat=geometry(obj)
    h,leg=tri[mat==3],tri[mat==4]
    x=np.load(work/'original.npz')['x']
    ids=np.setdiff1d(leg,h)
    with (work/f'thigh{tag}.csv').open('x',newline='') as fp:
        for side,sign in [('L',1),('R',-1)]:
            v=ids[(x[ids,2]>=540)&(x[ids,2]<680)&(x[ids,0]*sign>0)]
            region=leg[np.isin(leg,v).all(1)]
            assert len(region)==974 and np.array_equal(np.unique(region),v)
            for folder,poses in [('samples',['leg'+side,'idle']),
                                 ('cycles',['calm'+side+'_'+str(t) for t in
                                            ([479,480,481,483,672,1485,1488,1992] if sign>0 else
                                             [665,671,672,673,960,1296,1303,1992])]),
                                 ('holdout',['short'+side+'_'+str(t) for t in (480,672)])]:
                for pose in poses:
                    views.julia_pose(work/(folder+tag)/(pose+'.txt'))
                    p=evaluated(obj)
                    result=clearance(p,region,h)
                    emit(fp,dict(pose=pose,side=side,**{k.replace('sleeve','thigh'):v for k,v in result.items() if k!='pose'}))

if __name__=='__main__':
    work,tag=sys.argv[sys.argv.index('--')+1:]
    main(Path(work),tag)
