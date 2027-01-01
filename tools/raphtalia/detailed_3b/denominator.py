"""Match the original 2B/3A evaluated frame-one denominator for all 75 probes."""
import csv
from pathlib import Path
import sys
import bpy
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from cloth import BODY, RIG, areas, evaluated, geometry, views


def run(work, tag):
    bpy.context.scene.frame_set(1)
    views.arm = arm = bpy.data.objects[RIG]
    arm.animation_data_clear()
    obj = bpy.data.objects[BODY]
    tri,mat = geometry(obj)
    h = tri[mat==3]
    ref = evaluated(obj)
    raw = np.load(work/'original.npz')['x']
    print(tag,'frame-one vs stored basis, max mm',np.linalg.norm(ref-raw,axis=1).max())
    before = areas(ref,h)
    path = work/('baseline' if tag=='A' else 'final')/'samples'
    with (work/f'evaluated{tag}.csv').open('x',newline='') as output:
        writer = csv.writer(output)
        writer.writerow(['pose','expand','shrink'])
        for file in sorted(path.glob('*.txt')):
            views.julia_pose(file)
            p = evaluated(obj)
            valid = before>1e-4
            ratio = areas(p,h)[valid]/before[valid]
            writer.writerow([file.stem,(ratio>1.5).sum(),(ratio<.5).sum()])


if __name__=='__main__':
    work, tag = sys.argv[sys.argv.index('--')+1:]
    run(Path(work),tag)