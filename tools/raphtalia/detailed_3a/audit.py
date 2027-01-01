"""Run under Blender on a saved scene. Reuse the 2B BVH and frozen selections."""
from pathlib import Path
import csv
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'detailed_2b'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from prepare import BODY, RIG, REFERENCE, HAIR, evaluated, geometry, views
from measure import stats, tree, areas
from ticks import read


def inset(p, skirt, vertices):
    """Side-view estimate, in mm. The hakama is open, so no inside/outside solid test."""
    q = p[vertices]
    q = q[(q[:, 2] < 1090) & (abs(q[:, 0]) < 320)]
    depth = 0.
    for v in q * .001:
        side = 1 if v[0] > 0 else -1
        hit = skirt.ray_cast((side, v[1], v[2]), (-side, 0, 0))[0]
        if hit is not None and (hit.x - v[0])*side > depth:
            # Also require the vertex to be between the two outside surfaces.
            opposite = skirt.ray_cast((-side, v[1], v[2]), (side, 0, 0))[0]
            if opposite is not None and (v[0]-opposite.x)*side > 0:
                depth = max(depth, skirt.find_nearest(v)[3])
    return round(depth*1000, 2)


def run(work, tag, batch, count):
    views.arm = arm = bpy.data.objects[RIG]
    obj = bpy.data.objects[BODY]
    hair = [bpy.data.objects[k] for k in HAIR]
    bpy.context.scene.frame_set(1)
    arm.animation_data_clear()
    for o in [obj]+hair:
        assert o.data.shape_keys.key_blocks[REFERENCE].value == 0
    ref = evaluated(obj)
    data = np.load(work/'data.npz')
    art = data['art']
    tri, mat = geometry(obj)
    assert np.array_equal(tri, data['tri0']) and np.array_equal(mat, data['mat0'])
    tris = [tri[mat == i] for i in range(5)]
    material = np.zeros(len(ref), int)
    for i in (3, 2, 1, 4, 0):
        material[tris[i]] = i
    k = tris[2]
    masks = [(data['mask'+s][k].mean(1) > .5) & (material[k] == 2).all(1) for s in 'LR']
    assert [m.sum() for m in masks] == [17690, 20038]
    x, y, z = data['x0'][k].mean(1).T
    patch = (abs(abs(x)-108) < 42) & (abs(y) < 72) & (z > 1160) & (z < 1270)
    holes = [patch & (x > 0), patch & (x < 0)]
    source = np.load(work/'source.npz')['x']
    common = areas(source, k)
    rim = [m & (np.linalg.norm(art[k].mean(1)-w, axis=1) < 70)
           for m, w in zip(masks, ([454, 195, 1204], [0, -182, 1502]))]
    free = [m & (source[k, 1].mean(1) > 90) for m in masks]
    zones = dict(L=masks[0], R=masks[1], cuffL=rim[0], cuffR=rim[1],
                 edgeL=free[0], edgeR=free[1], holeL=holes[0], holeR=holes[1])
    vertices = np.unique(k[masks[0] | masks[1]])
    print('Zone sizes', {n: int(v.sum()) for n, v in zones.items()}, flush=True)
    bind = areas(ref, k)
    # Same FK input for both scenes. The two FBX runs are compared separately.
    files = [work/'B'/(r['pose']+'.txt') for r in read(work/'index.csv')]
    files += sorted((work/'baseline/samples').glob('*.txt'))
    cache = {}
    with (work/f'{tag}-{batch}.csv').open('x', newline='') as stream:
        for file in files[batch::count]:
            key = file.read_bytes()
            if key not in cache:
                views.julia_pose(file)
                p = evaluated(obj)
                row = stats(file.stem, p, hair, ref, tris, masks, holes, art, arm)
                after = areas(p, k)
                for name, mask in zones.items():
                    for prefix, base in [('a50', bind), ('common', common)]:
                        row[prefix+name] = int((abs(after[mask]/base[mask]-1) > .5).sum())
                row['inset_mm'] = 0.
                if row['p23']:
                    h = tree((p*.001).astype('f4').tolist(), tris[3])
                    row['inset_mm'] = inset(p, h, vertices)
                cache[key] = row
            row = dict(cache[key], pose=file.stem)
            writer = csv.DictWriter(stream, fieldnames=row)
            if not stream.tell():
                writer.writeheader()
            writer.writerow(row)
            stream.flush()
            print(file.stem, row['p23'], row['p22'], row['inset_mm'], flush=True)


if __name__ == '__main__':
    work, tag, batch, count = sys.argv[sys.argv.index('--')+1:]
    run(Path(work), tag, int(batch), int(count))
