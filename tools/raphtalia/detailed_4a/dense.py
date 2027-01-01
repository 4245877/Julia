"""BVH on Julia's CPU vertex stream, all 605 samples in wrist-at-bind body pose."""
from pathlib import Path
import sys
import numpy as np
from mathutils.kdtree import KDTree
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'detailed_3v'))
from contacts import tree, pairs, emit


def main(path):
    data=np.load(path/'surface.npz')
    x,f=data['x'],data['tri']
    pts=np.fromfile(path/'bind.f32','f4').reshape(-1,3)
    k=KDTree(len(pts))
    for i,v in enumerate(pts):
        k.insert(v,i)
    k.balance()
    rows=[k.find(v) for v in x[:,[0,2,1]]*[.001,.001,-.001]]
    order=np.array([v[1] for v in rows])
    assert max(v[2] for v in rows)<.00002 and len(np.unique(order))==len(pts)==len(x)
    frames=np.memmap(path/'sweep.bin','<f4',mode='r').reshape(5,121,len(pts),3)
    active=(data['w'][:,:30].sum(1)>0)[f].any(1)
    left=x[f,0].mean(1)>0
    def areas(q):
        a,b,c=q[f].transpose(1,0,2)
        return np.linalg.norm(np.cross(b-a,c-a),axis=1)
    ref=areas(pts[order])
    with (path/'sweep.csv').open('w',newline='') as stream:
        for name,seq in zip(['ro','op','pr','ot','to'],frames):
            for t,frame in enumerate(seq):
                q=frame[order]
                b=tree(q.tolist(),f)
                hits=pairs(b,b,f,f)
                h=hits[active[hits].any(1)]
                r=areas(q)/ref
                step=np.linalg.norm(frame-seq[max(t-1,0)],axis=1)
                row=dict(stroke=name,tick=t,max_mm=round(float(step.max()*1000),6))
                for side,sign in [('L',True),('R',False)]:
                    v=r[(left==sign)&active]
                    row['self'+side]=int((left[h[:,0]]==sign).sum())
                    row['min'+side]=round(float(v.min()),6)
                    row['max'+side]=round(float(v.max()),6)
                    row['area50'+side]=int((abs(v-1)>.5).sum())
                emit(stream,row)
            print(name,'121',flush=True)


if __name__=='__main__':
    main(Path(sys.argv[-1]))
