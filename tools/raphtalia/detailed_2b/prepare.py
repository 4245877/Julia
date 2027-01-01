"""Blender side of Detailed 2B. Inputs are read-only, coordinates exchanged in mm."""
import hashlib
from pathlib import Path
import sys

import bpy
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'detailed_2a'))
import scene
import views
from scene import BODY, RIG, CORRECTION, read, weights

HAIR = ['Hair.Back', 'Hair.Side.L', 'Hair.Side.R']
OBJECTS = [BODY] + HAIR


def evaluated(obj):
    result = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return read(result.data.vertices, 'co').astype(float) * 1000


def geometry(o):
    mesh = o.data
    mesh.calc_loop_triangles()
    return (read(mesh.loop_triangles, 'vertices', 3, 'i4'),
            read(mesh.loop_triangles, 'material_index', 1, 'i4'))


def extract(folder, original):
    s = bpy.context.scene
    arm = bpy.data.objects[RIG]
    body = bpy.data.objects[BODY]
    s.frame_set(1)
    info = {}
    for i, name in enumerate(OBJECTS):
        o = bpy.data.objects[name]
        assert np.allclose(np.array(o.matrix_world), np.eye(4))
        w = weights(o)
        tri, mat = geometry(o)
        print(name, len(o.data.vertices), o.data.materials.keys(), np.bincount(mat))
        for k, v in dict(x=read(o.data.vertices, 'co').astype(float)*1000, tri=tri,
                         mat=mat, names=list(w), w=np.stack(list(w.values()), axis=1)).items():
            info[k+str(i)] = v
    s.frame_set(3)
    info['art'] = evaluated(body)
    key = body.data.shape_keys.key_blocks[CORRECTION]
    key.mute = True
    bpy.context.view_layer.update()
    diff = np.linalg.norm(evaluated(body)-info['art'], axis=1)
    print('Author without shape >100 mm / max', (diff>100).sum(), diff.max())
    info['bones'] = list(arm.data.bones.keys())
    info['rest'] = [np.array(b.matrix_local) for b in arm.data.bones]
    info['delta'] = [np.array(b.matrix @ b.bone.matrix_local.inverted()) for b in arm.pose.bones]
    if hashlib.sha256(original.read_bytes()).hexdigest() != scene.SOURCE_SHA:
        raise ValueError('Expected audited v9')
    bpy.ops.wm.open_mainfile(filepath=str(original), load_ui=False, use_scripts=False)
    o = bpy.data.objects[BODY]
    print('2A reference vs v9, max mm', np.linalg.norm(scene.world(o)-info['art'],axis=1).max())
    old = weights(o)
    for side in 'LR':
        info['mask'+side] = sum(old[n+'.'+side] for n in ('clavicle', 'upper_arm', 'forearm'))
    np.savez(folder/'data.npz', **info)


def baseline(folder):
    views.arm = arm = bpy.data.objects[RIG]
    s = bpy.context.scene
    s.frame_set(1)
    arm.animation_data_clear()
    for name in ('bind','relaxed','idle','ready','resumed','reach'):
        views.julia_pose(folder/'julia'/(name+'.txt'))
        views.overlaps(name)
        if name == 'relaxed':
            wrists = [arm.pose.bones[k[3]].head.copy() for k in scene.SIDES]
        elif name == 'idle':
            print('wrists delta, mm', [(arm.pose.bones[k[3]].head-p).length*1000
                                        for k,p in zip(scene.SIDES, wrists)])


REFERENCE = 'Author | v9 reference'


def write_weights(obj, values):
    # Keep group order, including the original bind records used by Julia.
    names = list(obj.vertex_groups.keys())
    obj.vertex_groups.clear()
    for name, column in zip(names, values.T):
        group = obj.vertex_groups.new(name=name)
        full = np.flatnonzero(column == 1)
        if len(full):
            group.add(full.tolist(), 1., 'REPLACE')
        for i in np.flatnonzero((column > 0) & (column < 1)).tolist():
            group.add([i], float(column[i]), 'REPLACE')
    assert np.allclose(np.stack(list(weights(obj).values()), axis=1), values)
    assert np.allclose(values.sum(1), 1.) and (values>0).sum(1).max() <= 4


def build(folder, fit, dest):
    s = bpy.context.scene
    s.frame_set(1)
    src = np.load(folder/'data.npz')
    result = np.load(fit)
    arm = bpy.data.objects[RIG]
    old = {o.name:scene.surface_signature(o) for o in s.objects if o.type=='MESH'}
    delta = dict(zip(src['bones'],src['delta']))
    for k,name in enumerate(OBJECTS):
        obj = bpy.data.objects[name]
        mesh = obj.data
        p = result['x'+str(k)]
        w = result.get('w'+str(k),src['w'+str(k)])
        assert np.array_equal(src['x'+str(k)],read(mesh.vertices,'co').astype(float)*1000)
        assert list(src['names'+str(k)]) == list(obj.vertex_groups.keys())
        if k == 0:
            write_weights(obj,w)
            basis, key = mesh.shape_keys.key_blocks
            key.name = REFERENCE
            # Fit the existing, isolated frame-3 reference to the new weights.
            # None of these deltas enters the export or a working pose.
            matrices = np.array([delta[n][:3,:] for n in obj.vertex_groups.keys()])
            blend = (w @ matrices.reshape(len(w.T),12)).reshape(-1,3,4)
            rhs = src['art'] - 1000*blend[:,:,3]
            reference = np.linalg.solve(blend[:,:,:3],rhs[:,:,None])[:,:,0]
            mesh.shape_keys.animation_data.action.name = '2B | v9 reference only'
        else:
            basis = obj.shape_key_add(name='Basis')
            key = obj.shape_key_add(name=REFERENCE)
            reference = src['x'+str(k)]
            if 'w'+str(k) in result:
                write_weights(obj,w)
                matrices = np.array([delta[n][:3,:] for n in obj.vertex_groups.keys()]).reshape(len(w.T),12)
                before = (src['w'+str(k)]@matrices).reshape(-1,3,4)
                after = (w@matrices).reshape(-1,3,4)
                target = np.einsum('nij,nj->ni',before[:,:,:3],reference)
                target += 1000*(before[:,:,3]-after[:,:,3])
                reference = np.linalg.solve(after[:,:,:3],target[:,:,None])[:,:,0]
            for frame in range(1,6):
                key.value = float(frame==3)
                key.keyframe_insert(data_path='value', frame=frame)
            action = mesh.shape_keys.animation_data.action
            action.name = '2B | v9 reference only | '+name
            for fc in action.layers[0].strips[0].channelbags[0].fcurves:
                for point in fc.keyframe_points:
                    point.interpolation = 'CONSTANT'
        co = (p*.001).astype('f4').ravel()
        mesh.vertices.foreach_set('co',co)
        basis.data.foreach_set('co',co)
        key.data.foreach_set('co',(reference*.001).astype('f4').ravel())
        # Blender stores custom split normals relative to local corner spaces.
        # Preserve that layer and let the frames follow the changed geometry.
        mesh.update()
    arm.animation_data.action.name = '2B | pose references'
    s.frame_set(3)
    err = np.linalg.norm(evaluated(bpy.data.objects[BODY])-src['art'],axis=1)
    print('Author body max error vs 2A (mm)',err.max())
    assert err.max()<.03
    for frame in (1,2,3,4,5):
        s.frame_set(frame)
        for name in OBJECTS:
            assert bpy.data.objects[name].data.shape_keys.key_blocks[REFERENCE].value == float(frame==3)
    s.frame_set(1)
    assert old == {n:scene.surface_signature(bpy.data.objects[n]) for n in old}
    assert np.allclose(evaluated(bpy.data.objects[BODY]),result['x0'],atol=.0002)
    if dest.exists():
        raise FileExistsError(dest)
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(dest),compress=True,relative_remap=False)


def export(path):
    if path.exists():
        raise FileExistsError(path)
    bpy.context.scene.frame_set(1)
    for name in OBJECTS:
        obj = bpy.data.objects[name]
        assert list(obj.data.shape_keys.key_blocks.keys()) == ['Basis',REFERENCE]
        if name == BODY:
            obj.data.shape_keys.key_blocks[REFERENCE].name = CORRECTION
        else:
            obj.shape_key_clear()
    scene.export(path)


if __name__ == '__main__':
    mode, directory, *args = sys.argv[sys.argv.index('--')+1:]
    dest = Path(directory).resolve()
    dest.mkdir(exist_ok=True, parents=True)
    if mode == 'extract':
        extract(dest, Path(args[0]).resolve())
    elif mode == 'baseline':
        baseline(dest)
    elif mode == 'build':
        build(Path(args[0]),Path(args[1]),dest/'Detailed_2B.blend')
    elif mode == 'export':
        export(dest/'Detailed_2B.fbx')
    else:
        raise ValueError(mode)
