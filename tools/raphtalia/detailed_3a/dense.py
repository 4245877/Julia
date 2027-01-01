"""Continuous tick coverage on both Ranked, both bypass and both inward roll tests."""
import csv
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'detailed_2b'))
from measure import tree, pairs
from prepare import BODY, RIG, OBJECTS, REFERENCE, geometry, evaluated, views


def vertex_gap(skirt, sleeve, height):
    """Minimum sleeve vertex to skirt surface, an upper bound on mesh clearance."""
    # Get a small search radius from a sparse subset, then check all candidates.
    best = min(skirt.find_nearest(v)[3] for v in sleeve[::128].tolist())
    for v in sleeve[sleeve[:, 2] <= height + best].tolist():
        distance = skirt.find_nearest(v, best)[3]
        if distance is not None:
            best = min(distance, best)
    return round(best * 1000, 4)


def run(folder, tag):
    bpy.context.scene.frame_set(1)
    views.arm = arm = bpy.data.objects[RIG]
    arm.animation_data_clear()
    for name in OBJECTS:
        assert bpy.data.objects[name].data.shape_keys.key_blocks[REFERENCE].value == 0
    body = bpy.data.objects[BODY]
    tri, mat = geometry(body)
    src = np.load(folder/'data.npz')
    assert np.array_equal(tri, src['tri0']) and np.array_equal(mat, src['mat0'])
    k, h = tri[mat == 2], tri[mat == 3]
    # Same tip sets as 2B, derived before posing the garment.
    material = np.zeros(len(body.data.vertices), int)
    for i in (3, 2, 1, 4, 0):
        material[tri[mat == i]] = i
    sleeves, tips = {}, {}
    for side, low in zip('LR', (845, 1180)):
        mask = (src['mask'+side][k].mean(1) > .5) & (material[k] == 2).all(1)
        ids = sleeves[side] = np.unique(k[mask])
        tips[side] = ids[src['art'][ids, 2] < low]
    skirt_ids = np.unique(h)
    kimono_ids = np.unique(k)
    local = np.searchsorted(kimono_ids, k)
    skirt = None
    with (folder/f'dense-{tag}.csv').open('x', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['id', 'tick', 'p23', 'tipX_mm', 'tipY_mm', 'tipZ_mm', 'vertex_gap_mm'])
        last = None
        for line in (folder/'dense.txt').read_text().splitlines():
            i, t = map(int, line.split())
            file = folder/'denseB'/f'r{i}_{t}.txt'
            side = 'L' if i < 39 else 'R'
            key = side, file.read_bytes()
            if key != last:
                views.julia_pose(file)
                p = (evaluated(body)*.001).astype('f4')
                # Only the arm moves. Reuse a tree after verifying every skirt
                # vertex, and reject triangles wholly above the skirt.
                if skirt is None:
                    base = p[skirt_ids]
                    skirt = tree(base.tolist(), np.searchsorted(skirt_ids, h))
                    height = base[:, 2].max()
                assert np.array_equal(p[skirt_ids], base)
                q = p[kimono_ids]
                low = q[:, 2] <= height
                test = low[local[:, 0]] | low[local[:, 1]] | low[local[:, 2]]
                upper = tree(q.tolist(), local[test])
                hits = len(pairs(upper, skirt, k[test], h))
                gap = '' if hits else vertex_gap(skirt, p[sleeves[side]], height)
                last = key
            tip = p[tips[side]].astype(float).mean(0)*1000
            writer.writerow([i, t, hits, *tip.round(6), gap])
            if t % 100 == 0:
                print(tag, i, t, hits, flush=True)
                stream.flush()


if __name__ == '__main__':
    folder, tag = sys.argv[sys.argv.index('--')+1:]
    run(Path(folder), tag)
