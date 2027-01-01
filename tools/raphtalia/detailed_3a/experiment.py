"""Blender-only ablations, without saving, exporting or changing the runtime rig."""
import csv
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'detailed_2b'))
from prepare import BODY, RIG, OBJECTS, REFERENCE, evaluated, geometry, write_weights, scene, views
from measure import tree, pairs, areas, volume


def no_roll(p, arm, source, ids):
    # Virtual follower, in memory only. A = F R(theta), B = F R(theta/2).
    # B A^-1 B retains the complete elbow flexion, shoulder motion and pivot.
    def delta(name):
        bone = arm.pose.bones[name]
        return np.array(bone.matrix @ bone.bone.matrix_local.inverted())
    result = p.copy()
    names = list(source['names'])
    for side in scene.SIDES:
        a, b = delta(side[2]), delta(side[9])
        diff = b@np.linalg.inv(a)@b-b
        weight = source['w'][ids, names.index(side[9])]
        result[ids] += weight[:, None]*(source['x'][ids]@diff[:3, :3].T+1000*diff[:3, 3])
    return result


def run(work):
    s = bpy.context.scene
    s.frame_set(1)
    views.arm = arm = bpy.data.objects[RIG]
    arm.animation_data_clear()
    for label in OBJECTS:
        assert bpy.data.objects[label].data.shape_keys.key_blocks[REFERENCE].value == 0
    body = bpy.data.objects[BODY]
    source = dict(np.load(work/'source.npz'))
    data = np.load(work/'data.npz')
    tri, mat = geometry(body)
    k, h, fur = [tri[mat == j] for j in (2, 3, 1)]
    material = np.zeros(len(source['x']), int)
    for i in (3, 2, 1, 4, 0):
        material[tri[mat == i]] = i
    ids = np.setdiff1d(k, tri[mat != 2])
    sleeves = [k[(data['mask'+side][k].mean(1) > .5) & (material[k] == 2).all(1)] for side in 'LR']
    with (work/'experiment.csv').open('x', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['pose', 'variant', 'p23', 'p22', 'p21', 'a50L', 'volL', 'a50R', 'volR'])
        for mode in ('2B', 'noRoll', 'weightsOnly'):
            if mode == 'weightsOnly':
                write_weights(body, np.load(work/'fit.npz')['w'])
            for name in ('r33_247', 'r29_115', 'r66_177', 'r74_247', 'r36_247', 'r71_247',
                         'r75_69', 'relaxed', 'elbows', 'lateral', 'forward'):
                views.julia_pose(work/('B' if '_' in name else 'baseline/samples')/(name+'.txt'))
                p = evaluated(body)
                if mode == 'noRoll':
                    p = no_roll(p, arm, source, ids)
                pts = (p*.001).astype('f4').tolist()
                a, b, c = (tree(pts, faces) for faces in (k, h, fur))
                row = [name, mode, len(pairs(a, b, k, h)), len(pairs(a, a, k, k)), len(pairs(a, c, k, fur))]
                for faces in sleeves:
                    ratio = areas(p, faces)/areas(source['x'], faces)
                    row.extend([int((abs(ratio-1) > .5).sum()), round(volume(p, faces)/volume(source['x'], faces), 5)])
                writer.writerow(row)
                print(*row, flush=True)


if __name__ == '__main__':
    run(Path(sys.argv[sys.argv.index('--')+1]))
