"""Additional checks in pelvis space and on the represented lower leg, mm."""
import csv
import hashlib
from pathlib import Path
import sys
import bpy
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from cloth import Survey, BODY, RIG, REFERENCE, OBJECTS, evaluated, views, tree


def inspect(work, tag):
    bpy.context.scene.frame_set(1)
    arm = views.arm = bpy.data.objects[RIG]
    arm.animation_data_clear()
    for name in OBJECTS:
        key = bpy.data.objects[name].data.shape_keys.key_blocks[REFERENCE]
        assert not key.value
        key.mute = True
    obj = bpy.data.objects[BODY]
    h = Survey(work,obj)
    x = h.x
    belt = h.belt
    leg = np.setdiff1d(h.groups[4],h.v)
    root = arm.pose.bones['root.x_01']
    # Include the full upper guard, even vertices on seams or following the spine.
    names = 'bind legL legL75 legR legR75 step step50 stepR stepR50 shiftL shiftR idle ready resumed torso'.split()
    files = [work/('baseline' if tag=='A' else 'final')/'samples'/(n+'.txt') for n in names]
    files += [work/('motion'+tag)/(n+'.txt') for n in ('step_11','stepR_11','legL_11','legR_11','mix_relaxed_legR')]
    with (work/('zones'+tag+'.csv')).open('x',newline='') as out:
        for file in files:
            views.julia_pose(file)
            p = evaluated(obj)
            pose = np.array(root.matrix)
            pose[:3,3] *= 1000
            local = (p-pose[:3,3]) @ np.linalg.inv(pose[:3,:3]).T
            if file.stem == 'bind':
                base = local.copy()
                print('upper guard, pelvis coordinates mm',base[belt].min(0),base[belt].max(0))
            assert np.array_equal(p.shape,x.shape)
            row = dict(pose=file.stem, belt_sha=hashlib.sha256(local[belt].tobytes()).hexdigest(),
                       belt_motion_mm=round(np.linalg.norm(local[belt]-base[belt],axis=1).max(),5))
            skirt = tree((p*.001).astype('f4').tolist(),h.h)
            for sign, side in ((1,'L'),(-1,'R')):
                for z0,z1,name in [(-1,140,'foot'),(140,355,'shin'),(355,540,'knee'),(540,680,'thigh')]:
                    ids = leg[(x[leg,0]*sign>0)&(x[leg,2]>=z0)&(x[leg,2]<z1)]
                    # Vertex-to-surface upper bound. Bound the nearest search progressively.
                    best = 1.
                    for vertex in (p[ids]*.001).tolist():
                        distance = skirt.find_nearest(vertex,best)[3]
                        if distance is not None:
                            best = min(distance,best)
                    row[name+side+'_mm'] = round(1000*best,3)
                for key, lo, hi in [('flank',160,500), ('inner',45,160)]:
                    ids = h.rim[(x[h.rim,0]*sign>lo)&(x[h.rim,0]*sign<=hi)]
                    row[key+side+'_mm'] = round(np.linalg.norm(local[ids]-base[ids],axis=1).mean(),4)
            if not out.tell():
                csv.DictWriter(out,fieldnames=row).writeheader()
            csv.DictWriter(out,fieldnames=row).writerow(row)
            out.flush()


if __name__=='__main__':
    work, tag = sys.argv[sys.argv.index('--')+1:]
    inspect(Path(work),tag)