"""Blender, Detailed 2B -> a new scene. Reopen that scene to export it."""
from pathlib import Path
import hashlib
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'detailed_2b'))
from prepare import BODY, RIG, OBJECTS, REFERENCE, scene, evaluated, weights, read, geometry, export, write_weights

BLEND_SHA = 'dcd1e58f48b250986a88bf9b430b9c4c50a503b720a15e859cb4775039db63b2'


def source(body):
    groups = weights(body)
    return dict(x=read(body.data.vertices, 'co').astype(float)*1000,
                names=list(groups), w=np.stack(list(groups.values()), axis=1))


def signatures():
    meshes = {}
    for obj in bpy.context.scene.objects:
        if obj.type != 'MESH':
            continue
        layer = obj.data.attributes.get('custom_normal')
        split = hashlib.sha256(read(layer.data, 'value', 2, 'i2').tobytes()).hexdigest() if layer else None
        meshes[obj.name] = (scene.surface_signature(obj), split)
    images = {i.name: hashlib.sha256(i.packed_file.data).hexdigest() for i in bpy.data.images if i.packed_file}
    return meshes, images


def check(work):
    s = bpy.context.scene
    body = bpy.data.objects[BODY]
    rig = bpy.data.objects[RIG]
    info = np.load(work/'data.npz')
    assert list(rig.data.bones.keys()) == list(info['bones'])
    assert np.array_equal([np.array(b.matrix_local) for b in rig.data.bones], info['rest'])
    assert repr(signatures()) == (work/'surfaces.txt').read_text(encoding='utf8')
    tri, mat = geometry(body)
    assert np.array_equal(tri, info['tri0']) and np.array_equal(mat, info['mat0'])
    for frame in (1, 2, 3, 4, 5):
        s.frame_set(frame)
        for name in OBJECTS:
            assert bpy.data.objects[name].data.shape_keys.key_blocks[REFERENCE].value == float(frame == 3)
    s.frame_set(3)
    err = np.linalg.norm(evaluated(body)-info['art'], axis=1)
    print('Author vs corrected 2A, max mm', err.max())
    assert err.max() < .03
    s.frame_set(1)
    fit = np.load(work/'fit.npz')
    current = source(body)
    assert np.array_equal(current['w'], fit['w'])
    assert np.array_equal((fit['x']*.001).astype('f4'), read(body.data.vertices, 'co'))
    assert np.allclose(evaluated(body), fit['x'], rtol=0, atol=.0004)
    fixed = np.unique(info['tri0'][info['mat0'] != 2])
    base = np.load(work/'source.npz')
    for k in ('x', 'w'):
        assert np.array_equal(current[k][fixed], base[k][fixed])
    print('61 bind transforms, topology, UV, material slots, custom normals, eyelids and protected vertices OK')


def build(body, work):
    s = bpy.context.scene
    arm = bpy.data.objects[RIG]
    base = np.load(work/'source.npz')
    fit = np.load(work/'fit.npz')
    now = source(body)
    assert all(np.array_equal(now[k], base[k]) for k in now)
    mesh = body.data
    basis, key = mesh.shape_keys.key_blocks
    assert key.name == REFERENCE
    # Only the old author reference at frame 3 needs re-inversion. Nothing is
    # animated or corrected on the runtime mesh.
    s.frame_set(3)
    target = evaluated(body)
    transforms = np.array([np.array(arm.pose.bones[n].matrix @ arm.data.bones[n].matrix_local.inverted())[:3]
                           for n in body.vertex_groups.keys()])
    s.frame_set(1)
    w = fit['w']
    changed = np.any(w != base['w'], axis=1)
    blend = (w[changed] @ transforms.reshape(len(transforms), 12)).reshape(-1, 3, 4)
    rhs = target[changed]*.001-blend[:, :, 3]
    corrected = read(key.data, 'co')
    corrected[changed] = np.linalg.solve(blend[:, :, :3], rhs[:, :, None])[:, :, 0]
    write_weights(body, w)
    p = (fit['x']*.001).astype('f4').ravel()
    mesh.vertices.foreach_set('co', p)
    basis.data.foreach_set('co', p)
    key.data.foreach_set('co', corrected.ravel())
    mesh.update()  # keep the custom corner layer in the local frames, as in 2B
    arm.animation_data.action.name = '3A | pose references'
    mesh.shape_keys.animation_data.action.name = '3A | v9 reference only'
    check(work)


def main(mode, folder, dest=None):
    work = Path(folder).resolve()
    body = bpy.data.objects[BODY]
    bpy.context.scene.frame_set(1)
    if mode == 'export':
        check(work)
        export(Path(dest).resolve()/'Detailed_3A.fbx')
        return
    if hashlib.sha256(Path(bpy.data.filepath).read_bytes()).hexdigest() != BLEND_SHA:
        raise ValueError('Expected the audited Detailed_2B.blend')
    if mode == 'source':
        info = np.load(work/'data.npz')
        tri, mat = geometry(body)
        assert np.array_equal(tri, info['tri0']) and np.array_equal(mat, info['mat0'])
        (work/'surfaces.txt').write_text(repr(signatures()), encoding='utf8')
        np.savez(work/'source.npz', **source(body))
    elif mode == 'build':
        dest = Path(dest).resolve()
        dest.mkdir(parents=True, exist_ok=True)
        path = dest/'Detailed_3A.blend'
        if path.exists() or path.with_suffix('.fbx').exists():
            raise FileExistsError(path)
        build(body, work)
        # Keep even the four unreferenced display-base maps packed in the input.
        # The selection for FBX still includes only the ten character meshes.
        for image in bpy.data.images:
            if image.packed_file and not image.users:
                image.use_fake_user = True
        bpy.context.preferences.filepaths.save_version = 0
        bpy.ops.wm.save_as_mainfile(filepath=str(path), compress=True, relative_remap=False)
    else:
        raise ValueError(mode)


if __name__ == '__main__':
    main(*sys.argv[sys.argv.index('--')+1:])
