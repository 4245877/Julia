"""Blender cloth audit on Julia FK. All selections are frozen in 3A bind space."""
import csv
from pathlib import Path
import sys
import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'detailed_3a'))
from audit import inset
from prepare import BODY, RIG, REFERENCE, OBJECTS, geometry, evaluated, views, write_weights
from measure import tree, pairs, areas, volume


def rim_ids(x, v):
    # Track one lowest bind vertex in each 2 degree sector, starting at +Y.
    a = np.arctan2(x[v, 0], x[v, 1])
    order = np.argsort(x[v, 2])
    sectors, first = np.unique(np.floor(np.degrees(a[order]) / 2), return_index=True)
    ids = v[order[first]]
    assert len(ids) == 180 and x[ids, 2].max() < 350
    return ids, ids[abs(sectors+.5) < 30]


def crossing(q, r):
    # Local separation along the triangle normal, not a solid penetration depth.
    n = np.cross(q[:,1]-q[:,0], q[:,2]-q[:,0])
    n /= np.maximum(np.linalg.norm(n, axis=1)[:,None], 1e-12)
    dist = np.einsum('ijk,ik->ij', r-q[:,0,None], n)
    return np.minimum(dist.max(1), -dist.min(1)).clip(0)


class Survey:
    def __init__(self, folder, obj):
        a = np.load(folder/'original.npz')
        self.x, self.w, self.names = a['x'], a['w'], a['names']
        t, m = geometry(obj)
        assert np.array_equal(t,a['tri']) and np.array_equal(m,a['mat'])
        self.groups = [t[m==i] for i in range(5)]
        self.h = self.groups[3]
        self.v = np.unique(self.h)
        self.rim, self.rear = rim_ids(self.x, self.v)
        self.belt = self.v[self.x[self.v,2] >= 850]
        self.base = areas(self.x,self.h)
        self.vol = volume(self.x,self.h)
        self.ref = self.x[self.h].mean(1)
        self.cache = {}
        print('belt, rear count, rear bind Z min/max', len(self.belt), len(self.rear),
              *np.percentile(self.x[self.rear,2],[0,100]),flush=True)

    def stats(self, p, label, detail, quick=False):
        x, f = self.x, self.h
        row = {}
        # Rebuild for every different lower-body surface, including mixed poses.
        q = (p*.001).astype('f4')
        pts = q.tolist()
        skirt = tree(pts,f)
        for j in [0,2,4,3,1]:
            if quick and j == 1:
                continue
            faces = self.groups[j]
            if j != 3:
                z = q[:,2] <= q[self.v,2].max()
                faces = faces[z[faces].any(1)]
            other = skirt if j == 3 else tree(pts,faces)
            hits = pairs(other,skirt,faces,f)
            key = 'p31' if j==1 else f'p{j}3'
            row[key] = len(hits)
            a, b = faces[hits[:,0]], f[hits[:,1]]
            side = x[a,0].mean(1)>0
            row[key+'L'] = int(side.sum())
            if j in (0,2):
                for left, suffix in [(True,'L'),(False,'R')]:
                    ids = np.unique(faces)
                    ids = ids[(x[ids,0]>0)==left]
                    row[key+suffix+'_mm'] = inset(p,skirt,ids) if (side==left).any() else 0
            if len(hits) and detail is not None:
                plane = np.minimum(crossing(p[a],p[b]),crossing(p[b],p[a]))
                center = p[a].mean(1)
                for k in range(len(hits)):
                    detail.writerow([label, key, 'L' if side[k] else 'R', *center[k].round(2),
                                     a[k,0],b[k,0],self.names[self.w[a[k]].sum(0).argmax()],
                                     round(plane[k],4)])
        after = areas(p,f)
        r = after / np.maximum(self.base,1e-4)
        valid = self.base>1e-4
        row['expand'] = int((valid & (r>1.5)).sum())
        row['shrink'] = int((valid & (r<.5)).sum())
        for name, zone in [('center',abs(self.ref[:,0])<75),('upper',self.ref[:,2]>600),
                           ('flank',abs(self.ref[:,0])>200)]:
            row['a50_'+name] = int((valid & zone & (abs(r-1)>.5)).sum())
        row['area'] = round(after.sum()/self.base.sum(),6)
        row['volume'] = round(volume(p,f)/self.vol,6)
        row['width_mm'] = round(np.ptp(p[self.v,0]),3)
        dr = p[self.rear,2]-x[self.rear,2]
        row['rear_mm'] = round(dr.max(),3)
        row['rear_mean_mm'] = round(dr.mean(),3)
        row['rear_top_mm'] = round(p[self.rear,2].max(),3)
        for sign, name in ((1,'L'),(-1,'R')):
            ids = self.rim[x[self.rim,0]*sign>160]
            row['edge'+name+'_mm'] = round(np.linalg.norm(p[ids]-x[ids],axis=1).mean(),3)
        return row


def run(folder, tag, variant, names):
    obj = bpy.data.objects[BODY]
    arm = views.arm = bpy.data.objects[RIG]
    bpy.context.scene.frame_set(1)
    arm.animation_data_clear()
    for n in OBJECTS:
        key = bpy.data.objects[n].data.shape_keys.key_blocks[REFERENCE]
        assert key.value == 0
        key.mute = True
    audit = Survey(folder,obj)
    sample = 'final' if tag=='B' else 'baseline'
    files = sorted((folder/sample/'samples').glob('*.txt'))
    motion = sorted((folder/('motion'+tag)).glob('*.txt'))
    if variant:
        available = {file.stem:file for file in files+motion}
        files = [available[n] for n in names]
    else:
        assert len(files)==75 and len(motion)>=45
        files += motion
    for model in variant.split(',') if variant else [tag]:
        if variant and model!='A':
            write_weights(obj,np.load(folder/(model+'.npz'))['w'])
            obj.data.update()
        cache = {}
        with (folder/('cloth'+model+'.csv')).open('x',newline='') as out, \
             (folder/('pairs'+model+'.csv')).open('x',newline='') as contact:
            details = csv.writer(contact)
            details.writerow(['pose','pair','side','x','y','z','vertex0','vertex3','bone','local_mm'])
            for file in files:
                key = file.read_bytes()
                if key not in cache:
                    views.julia_pose(file)
                    p = evaluated(obj)
                    row = audit.stats(p,file.stem,details,bool(variant))
                    # For duplicate poses keep a link to the detailed pair table.
                    row['source'] = file.stem
                    cache[key] = row
                row = dict(pose=file.stem,**cache[key])
                writer = csv.DictWriter(out,fieldnames=row)
                if not out.tell():
                    writer.writeheader()
                writer.writerow(row)
                out.flush()
                print(model,file.stem,*[row.get(k,'-') for k in ('p33','expand','shrink','rear_mm','p43','p03','p23','volume')],flush=True)


if __name__ == '__main__':
    folder, tag, *args = sys.argv[sys.argv.index('--')+1:]
    run(Path(folder),tag,args[0] if args else '',args[1:])