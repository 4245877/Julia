"""Work only on the audited 3A, in Blender. Coordinates exchanged in mm."""
import hashlib
from pathlib import Path
import sys
import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'detailed_3a'))
from model import BODY, RIG, OBJECTS, REFERENCE, read, signatures, source, write_weights, export
from prepare import evaluated, geometry, views, scene

ORIGINAL = '95c553b79c790b06c04110756f0bb41934f46a9a66bc0581086e91b5ff116005'


def extract(work, body, arm):
    tri, mat = geometry(body)
    data = source(body)
    print('triangles', np.bincount(mat), 'vertices', len(data['x']), body.data.materials.keys())
    for b in arm.data.bones:
        if b.name in data['names']:
            print(list(data['names']).index(b.name), b.name, (np.array(b.head_local)*1000).round(2))
    (work/'surfaces.txt').write_text(repr(signatures()), encoding='utf8')
    bpy.context.scene.frame_set(3)
    np.savez(work/'original.npz', **data, tri=tri, mat=mat, bones=list(arm.data.bones.keys()),
             rest=[np.array(b.matrix_local) for b in arm.data.bones], art=evaluated(body))
    bpy.context.scene.frame_set(1)


def create(mode, work, body, arm, dest):
    s = bpy.context.scene
    path = dest/'Detailed_3B.blend'
    data = np.load(work/'original.npz')
    w = np.load(work/'fit.npz')['w']
    changed = np.any(w!=data['w'],axis=1)
    mesh = body.data
    basis, key = mesh.shape_keys.key_blocks
    assert key.name == REFERENCE
    assert mode in ('build','export')
    if mode == 'build':
        dest.mkdir(exist_ok=True,parents=True)
        if path.exists() or path.with_suffix('.fbx').exists():
            raise FileExistsError(path)
        assert np.array_equal(source(body)['w'],data['w'])
        # Re-invert the Blender-only author reference at the changed vertices.
        s.frame_set(3)
        transforms = np.array([np.array(arm.pose.bones[n].matrix @ arm.data.bones[n].matrix_local.inverted())[:3]
                               for n in body.vertex_groups.keys()])
        s.frame_set(1)
        blend = (w[changed] @ transforms.reshape(len(transforms),12)).reshape(-1,3,4)
        rhs = data['art'][changed]*.001-blend[:,:,3]
        corrected = read(key.data,'co')
        corrected[changed] = np.linalg.solve(blend[:,:,:3],rhs[:,:,None])[:,:,0]
        key.data.foreach_set('co',corrected.ravel())
        write_weights(body,w)
        mesh.update()
        arm.animation_data.action.name = '3B | pose references'
        mesh.shape_keys.animation_data.action.name = '3B | v9 reference only'
        for image in bpy.data.images:
            if image.packed_file and not image.users:
                image.use_fake_user = True

    tri, mat = geometry(body)
    assert np.array_equal(tri,data['tri']) and np.array_equal(mat,data['mat'])
    assert not changed[tri[mat!=3]].any() and not changed[data['x'][:,2]>=850].any()
    current = source(body)
    assert np.array_equal(current['w'],w) and np.array_equal(current['x'],data['x'])
    assert np.array_equal(read(basis.data,'co'),read(mesh.vertices,'co'))
    assert list(arm.data.bones.keys()) == list(data['bones'])
    assert np.array_equal([np.array(b.matrix_local) for b in arm.data.bones],data['rest'])
    sig = signatures()
    assert repr(sig) == (work/'surfaces.txt').read_text(encoding='utf8') and len(sig[1])==17
    assert np.allclose(w.sum(1),1) and (w>=0).all() and np.count_nonzero(w,axis=1).max()<=4
    for frame in range(1,6):
        s.frame_set(frame)
        for name in OBJECTS:
            assert bpy.data.objects[name].data.shape_keys.key_blocks[REFERENCE].value == float(frame==3)
    s.frame_set(3)
    err = np.linalg.norm(evaluated(body)-data['art'],axis=1).max()
    assert err<.03
    print('3B checked, 3A bind XYZ identical, protected weights intact, changed:',changed.sum(),
          'max error, frame 3 mm:',err, 'weight sum:',abs(w.sum(1)-1).max(),flush=True)
    s.frame_set(1)
    assert np.allclose(evaluated(body),data['x'],rtol=0,atol=.0004)
    if mode == 'build':
        bpy.context.preferences.filepaths.save_version = 0
        bpy.ops.wm.save_as_mainfile(filepath=str(path),compress=True,relative_remap=False)
    else:
        assert Path(bpy.data.filepath).resolve()==path
        export(path.with_suffix('.fbx'))


def main(mode, folder, *args):
    work = Path(folder).resolve()
    bpy.context.scene.frame_set(1)
    body, arm = (bpy.data.objects[k] for k in (BODY, RIG))
    if mode != 'export':
        assert hashlib.sha256(Path(bpy.data.filepath).read_bytes()).hexdigest() == ORIGINAL
    if mode == 'source':
        extract(work, body, arm)
        return
    create(mode, work, body, arm, Path(args[0]).resolve())


if __name__ == '__main__':
    main(*sys.argv[sys.argv.index('--')+1:])