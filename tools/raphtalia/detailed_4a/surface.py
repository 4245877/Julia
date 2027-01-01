"""Measure 3B in Blender at Julia FK, with ordinary 3V material masks."""
from pathlib import Path
import sys
import numpy as np
import bpy

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'detailed_3v'))
from contacts import setup, geometry, evaluated, pairs, tree, emit, views
from mesh import group_tree
from cloth import inset
from scene import weights, read
from anatomy import fingers, SIDES


def inspect(path):
    obj, arm = setup()
    tri, mat = geometry(obj)
    skin, skirt, kimono = (tri[mat == i] for i in [0,3,2])
    w = weights(obj)
    names = [n for s in range(2) for chain in fingers(s) for n in chain] + [SIDES[i][3] for i in range(2)]
    wt = np.array([w[n] for n in names]).T
    active = wt[:,:30].sum(1)>0
    mask = active[skin].any(1)
    x = read(obj.data.vertices,'co').astype(float)*1000
    left = x[skin,0].mean(1)>0
    ids = np.unique(skin[(wt.sum(1)>0)[skin].any(1)])
    f = np.searchsorted(ids,skin[(wt.sum(1)>0)[skin].any(1)])
    b = arm.data.bones
    heads = np.array([b[n].head_local[:] for n in names])*1000
    ends = np.array([b[n].tail_local[:] for n in names])*1000
    print('hand mesh',len(ids),len(f),'finger faces',mask.sum(),'skin',len(skin),flush=True)
    np.savez(path/'surface.npz',x=x[ids],w=wt[ids],names=names,tri=f,ids=ids,heads=heads,ends=ends)
    labels = wt[skin].sum(1).argmax(1)
    with (path/'blender.csv').open('w',newline='') as output:
        for file in sorted(path.glob('*.txt')):
            views.julia_pose(file)
            p = evaluated(obj)
            q = (p*.001).astype('f4')
            s = group_tree(q,skin)
            both = pairs(s,s,skin,skin)
            hits = both[mask[both].any(1)]
            row = dict(pose=file.stem)
            for sign,side in [(True,'L'),(False,'R')]:
                h = hits[left[hits[:,0]]==sign]
                row['self'+side] = len(h)
                for k,d in enumerate('TIMRP'):
                    row[d+side] = int(((labels[h]%15//3==k)&(labels[h]<30)).any(1).sum())
            hak = group_tree(q,skirt)
            for m,g in [(0,skin),(2,kimono)]:
                j = pairs(s if m==0 else group_tree(q,g),hak,g,skirt)
                a = g[j[:,0]]
                row[f'p{m}3'] = len(a)
                row[f'p{m}3L'] = int((x[a,0].mean(1)>0).sum())
                if m==0:
                    row['nonDigit03'] = int((~mask[j[:,0]]).sum())
                    row['R_mm'] = inset(p,hak,np.unique(g)[x[np.unique(g),0]<0]) if len(a)>row['p03L'] else 0
            np.savez(path/(file.stem+'.npz'),x=p[ids],hits=np.searchsorted(ids,skin[hits]))
            emit(output,row)
            print(file.stem,row['selfL'],row['selfR'],row['p03'],row['p23'],flush=True)


if __name__=='__main__':
    inspect(Path(sys.argv[-1]))
