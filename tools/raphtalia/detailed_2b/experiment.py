"""Offline ablation. Compare the same four-weight LBS with one virtual cuff bone.
The guide only translates with the wrist. This cancels axial rotation
in the pure pronation/supination test, but also removes swing during flexion.
"""
from pathlib import Path
import csv
import sys
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from measure import areas, volume, pairs, tree, scene


def matrices(path):
    c = np.eye(4)[[0,2,1,3]]
    c[1] *= -1
    return {v[0]:c@np.asarray(v[1:],float).reshape(4,4)@c.T
            for v in map(str.split,path.read_text().splitlines())}


def skin(p,ids,weights,m):
    a = m[ids,:3]
    v = np.column_stack((p,np.full(len(p),1000)))
    return np.einsum('nk,nkij,nj->ni',weights,a,v)


def compare(data,fit,poses,output):
    f = data['tri0'][data['mat0']==2]
    r = data['maskR'][f].mean(1)>.5
    ribbon = np.unique(f[r])
    ribbon = ribbon[data['art'][ribbon,2]<1180]
    names = list(data['names0'])
    fore,helper = [names.index(scene.SIDES[1][k]) for k in (2,9)]
    wrist = data['rest'][list(data['bones']).index(scene.SIDES[1][3]),:3,3]*1000
    with output.open('x',newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('case','pose','A50_R','self_R','ribbon_mm','volume_R'))
        for label,base,weights in [('2A',data,data),('weights',data,fit),('2B',fit,fit),
                                   ('one_guide',fit,fit)]:
            x = base['x0']
            w = weights['w0']
            ids = np.argsort(-w,axis=1,kind='stable')[:,:4]
            compact = np.take_along_axis(w,ids,axis=1)
            if label=='one_guide':
                # Transfer only the garment's half-twist slot. No fifth influence.
                ids[ids==helper] = len(names)
            ref = areas(x,f[r])
            for key in ('relaxed','roll','reverse','elbows','forward','lateral','reach'):
                values = matrices(poses/(key+'.txt'))
                m = np.stack([values[k] for k in names]+[np.eye(4)])
                m[-1,:3,3] = m[fore,:3,3]+(m[fore,:3,:3]@wrist-wrist)*.001
                q = skin(x,ids,compact,m)
                bv = tree((q*.001).astype('f4').tolist(),f)
                hits = pairs(bv,bv,f,f)
                writer.writerow((label,key,(abs(areas(q,f[r])/ref-1)>.5).sum(),r[hits].any(1).sum(),
                                 round(float(np.linalg.norm(q[ribbon]-x[ribbon],axis=1).mean()),2),
                                 round(float(volume(q,f[r])/volume(x,f[r])),4)))


if __name__=='__main__':
    data,fit,poses,output = sys.argv[sys.argv.index('--')+1:]
    compare(np.load(data),np.load(fit),Path(poses),Path(output))
