"""Replay Julia node deltas in Blender, with reference-only shapes and constraints off."""
import csv
from pathlib import Path
import sys

import bpy
import numpy as np
from mathutils.bvhtree import BVHTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
from prepare import BODY, RIG, HAIR, evaluated, geometry, scene, views


def tree(points, faces):
    return BVHTree.FromPolygons(points, faces.tolist(), all_triangles=True)


def pairs(a,b,f,g):
    ids = np.array(a.overlap(b),dtype='i4').reshape(-1,2)
    if a is b:
        ids = ids[ids[:,0]<ids[:,1]]
    shared = (f[ids[:,0],:,None] == g[ids[:,1],None,:]).any((1,2))
    return ids[~shared]


def cross(x,f):
    a,b,c = x[f].transpose(1,0,2)
    return np.cross(b-a,c-a)


def areas(x,f):
    return np.linalg.norm(cross(x,f),axis=1)


def volume(x,f):
    # Signed tetrahedra with a common cap point for the open patch.
    a = x[f[:,0]]
    return abs(np.einsum('ij,ij->',a-a.mean(0),cross(x,f)))/6


def stats(label, p, hair, reference, tris, masks, armholes, art, arm):
    row = dict(pose=label)
    pts = (p*.001).astype('f4').tolist()
    trees = [tree(pts,f) for f in tris]
    for i,j in [(2,3),(4,3),(0,3),(0,2),(2,1),(3,1),(0,0),(2,2),(3,3)]:
        hits = pairs(trees[i],trees[j],tris[i],tris[j])
        row[f'p{i}{j}'] = len(hits)
        if j==3 and i in (0,2):
            row[f'p{i}3_left'] = int((p[tris[i][hits[:,0]],0].mean(1)>0).sum())
        if i==j==2:
            for side,mask in zip('LR',masks):
                row['self'+side] = int(mask[hits].any(1).sum())
            for side,mask in zip('LR',armholes):
                row['armholeSelf'+side] = int(mask[hits].any(1).sum())
    for obj in hair:
        q = evaluated(obj)
        h = tree((q*.001).astype('f4').tolist(),geometry(obj)[0])
        row[obj.name] = len(trees[2].overlap(h))
    for key, f in [('K',tris[2]),('H',tris[3]),('L',tris[2][masks[0]]),('R',tris[2][masks[1]])]:
        before = areas(reference,f)
        after = areas(p,f)
        valid = before>1e-4
        ratio = after[valid]/before[valid]
        if key=='K':
            for side,mask in zip('LR',armholes):
                row['armholeA50'+side] = int((mask[valid] & (abs(ratio-1)>.5)).sum())
        row['expand'+key] = int((ratio>1.5).sum())
        row['shrink'+key] = int((ratio<.5).sum())
        row['area'+key] = round(float(after.sum()/before.sum()),5)
        row['vol'+key] = round(float(volume(p,f)/volume(reference,f)),5)
        if key not in 'LR':
            continue
        idx = int(key=='R')
        wrist = ([454,195,1204],[0,-182,1502])[idx]
        rim = f[np.linalg.norm(art[f].mean(1)-wrist,axis=1)<70]
        point = arm.pose.bones[scene.SIDES[idx][2]]
        rot = np.array((point.matrix@point.bone.matrix_local.inverted()).to_3x3())
        dot = np.einsum('ij,ij->i',cross(reference,rim)@rot.T, cross(p,rim))
        row['rimBack'+key] = int((dot<0).sum())
        row['rimN'+key] = len(rim)
        row['sculptA50'+key] = int((abs(after/np.maximum(1e-9,areas(art,f))-1)>.5).sum())
        row['sculptRatio'+key] = round(float(after.sum()/areas(art,f).sum()),5)
        tip = np.unique(f)
        tip = tip[art[tip,2] < (845 if key=='L' else 1180)]
        row['ribbonTravel'+key] = round(float(np.linalg.norm(p[tip]-reference[tip],axis=1).mean()),3)
        hand = arm.pose.bones[scene.SIDES[idx][3]]
        row['ribbonHeight'+key] = round(float(p[tip,2].mean()-hand.head.z*1000),3)
    return row


def main(directory, path, data, samples):
    body = bpy.data.objects[BODY]
    views.arm = arm = bpy.data.objects[RIG]
    hair = [bpy.data.objects[n] for n in HAIR]
    s = bpy.context.scene
    s.frame_set(1)
    ref = evaluated(body)
    tri,mat = geometry(body)
    assert np.array_equal(tri,data['tri0']) and np.array_equal(mat,data['mat0'])
    tris = [tri[mat==i] for i in range(5)]
    art = data['art']
    material = np.zeros(len(ref),int)
    for i in [3,2,1,4,0]:
        material[tris[i]] = i
    masks = [(data['mask'+k][tris[2]].mean(1)>.5)&(material[tris[2]]==2).all(1) for k in 'LR']
    assert [int(m.sum()) for m in masks] == [17690,20038]
    # Frozen triangle selection in 2A space, including the torso side of the seam.
    x,y,z = data['x0'][tris[2]].mean(1).T
    patch = (abs(abs(x)-108)<42)&(abs(y)<72)&(z>1160)&(z<1270)
    armholes = [patch&(x>0),patch&(x<0)]
    if not samples:
        views.reference_checks(s)
    def emit(label,p):
        row = stats(label,p,hair,ref,tris,masks,armholes,art,arm)
        if not stream.tell():
            csv.DictWriter(stream,fieldnames=row).writeheader()
        csv.DictWriter(stream,fieldnames=row).writerow(row)
        stream.flush()
        print(label,*(row[k] for k in ('p23','p43','p03','p02','p22','p33')),flush=True)
    with path.open('x',newline='') as stream:
        if not samples:
            s.frame_set(3)
            author = evaluated(body)
            print('reference vs 2A max mm',np.linalg.norm(author-art,axis=1).max())
            emit('author',author)
            for o in [body]+hair:
                if o.data.shape_keys:
                    o.data.shape_keys.key_blocks[1].mute = True
            bpy.context.view_layer.update()
            raw = evaluated(body)
            err = np.linalg.norm(raw-art,axis=1)
            print('raw vs author >100 / max mm', (err>100).sum(),err.max())
            for side,mask in zip('LR',masks):
                errors = err[np.unique(tris[2][mask])]
                print('raw sleeve',side,'>100 / max mm',(errors>100).sum(),errors.max())
            emit('raw',raw)
        s.frame_set(1)
        arm.animation_data_clear()
        for file in sorted(directory.glob('*.txt')):
            if samples and file.stem not in samples:
                continue
            views.julia_pose(file)
            emit(file.stem,evaluated(body))


if __name__=='__main__':
    directory,path,data,*samples = sys.argv[sys.argv.index('--')+1:]
    main(Path(directory),Path(path),np.load(data),samples)
