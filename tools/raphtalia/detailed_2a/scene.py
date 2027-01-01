"""Blender 5.3. Run from the project root. See ../README.md for the CLI."""
import hashlib
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

import bpy
import numpy as np
from mathutils import Matrix, Vector

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from anatomy import (Rig, MM, SIDES, HEAD, CHEST, PELVIS, ROOT, TAIL, X, Y, Z, fingers,
                     turn, smooth)
from skin import inverse_skin

BODY = 'Raphtalia.Body'
RIG = 'Detailed.2A'
CORRECTION = 'Author | right sleeve'
SOURCE_SHA = '47721b7b006b42ea8c2c44ea16e3d5995cd696f77a893ddfba504e44dddb1d12'


def read(items, field, count=3, dtype='f4'):
    result = np.empty(len(items)*count,dtype)
    items.foreach_get(field,result)
    return result.reshape(-1,count) if count>1 else result


def world(o):
    M = np.array(o.matrix_world)
    return (read(o.data.vertices,'co')@M[:3,:3].T + M[:3,3])*MM


def weights(o):
    w = np.zeros((len(o.vertex_groups),len(o.data.vertices)), 'f4')
    for v in o.data.vertices:
        for g in v.groups:
            w[g.group,v.index] = g.weight
    return dict(zip(o.vertex_groups.keys(),w))


def fit_body(p,body,eyes,python):
    m = body.data
    m.calc_loop_triangles()
    tri = read(m.loop_triangles,'vertices',3,'i4')
    mat = read(m.loop_triangles,'material_index',1,'i4')
    material = np.zeros(len(p),'i4')
    for i in [3,2,1,4,0]:
        material[tri[mat==i]] = i
    old = weights(body)
    with TemporaryDirectory() as directory:
        src,dst = (Path(directory)/f'{s}.npz' for s in ('input','fit'))
        np.savez(src,eyes=eyes,p=p,tri=tri,material=material,names=list(old),weights=list(old.values()))
        subprocess.run([python,'-B',str(HERE/'fit.py'),str(src),str(dst)],check=True)
        with np.load(dst) as data:
            return tuple(data[k] for k in ('bind','normals','keys','ids','w','correction'))


def set_skin(o, bind, normals, keys, ids, w, correction=None):
    m = o.data
    normal = read(m.corner_normals,'vector')@np.linalg.inv(np.array(o.matrix_world)[:3,:3])
    vi = read(m.loops,'vertex_index',1,'i4')
    normal = np.einsum('ni,nij->nj',normal,normals[vi])
    normal /= np.linalg.norm(normal,axis=1)[:,None]
    o.matrix_world = Matrix.Identity(4)
    o.vertex_groups.clear()
    for k,name in enumerate(keys):
        i,j = np.where((ids==k)&(w>0))
        if not len(i):
            raise ValueError(f'Empty skin group {name}')
        g = o.vertex_groups.new(name=str(name))
        values = w[i,j]
        full = values==1.
        if full.any():
            g.add(i[full].tolist(),1.,'REPLACE')
        for v,value in zip(i[~full].tolist(),values[~full].tolist()):
            g.add([v],value,'REPLACE')
    m.vertices.foreach_set('co',(bind*.001).astype('f4').ravel())
    m.update()
    m.normals_split_custom_set(normal.tolist())
    if correction is not None:
        o.shape_key_add(name='Basis')
        key = o.shape_key_add(name=CORRECTION)
        key.data.foreach_set('co',((bind+correction)*.001).astype('f4').ravel())
    o.modifiers[0].use_deform_preserve_volume = False


def replace_bones(arm, rig):
    arm.name = arm.data.name = RIG
    arm.hide_set(False)
    arm.select_set(True)
    bpy.context.view_layer.objects.active = arm
    bpy.ops.object.mode_set(mode='EDIT')
    bones = arm.data.edit_bones
    for b in list(bones):
        bones.remove(b)
    for name,B in rig.bind.items():
        b = bones.new(name)
        b.head = Vector(B[:3,3]*.001)
        b.tail = b.head+Vector(B[:3,1]*(rig.length[name]*.001))
        b.align_roll(Vector(B[:3,2]))
        b.use_deform = name!=ROOT
        if rig.parent[name]:
            b.parent = bones[rig.parent[name]]
            b.use_connect = (b.head-b.parent.tail).length < 1e-6
    bpy.ops.object.mode_set(mode='OBJECT')
    arm.data.display_type = 'STICK'
    arm.show_in_front = True
    groups = {n:arm.data.collections.new(n) for n in ('Body','Twist','Fingers','Tail')}
    for b in arm.data.bones:
        for c in list(b.collections):
            c.unassign(b)
        key = ('Twist' if 'twist' in b.name else 'Tail' if b.name==TAIL else
               'Fingers' if b.name.startswith('c_') else 'Body')
        groups[key].assign(b)
        b.color.palette = {'Body':'THEME04','Fingers':'THEME03','Tail':'THEME09','Twist':'THEME02'}[key]
    groups['Twist'].is_visible = False


def poses(arm, rig, body):
    scene = bpy.context.scene
    scene.timeline_markers.clear()
    labels = ['Bind Pose', 'Relaxed Idle', 'Author Pose', 'Finger flexion', 'Heel rise']
    scene.frame_start,scene.frame_end = 1,len(labels)
    # Local Y twist on the child cancels half the parent's axial rotation.
    # The sculpt reference has a separate measured roll, keyed only at marker 3.
    for side in SIDES:
        for k in [8,9,10]:
            b = arm.pose.bones[side[k]]
            c = b.constraints.new('COPY_ROTATION')
            c.name = 'Half axial twist'
            c.target, c.subtarget = arm, b.parent.name
            c.owner_space = c.target_space = 'LOCAL'
            c.use_x = c.use_z = False
            c.invert_y = True
            c.euler_order = 'YXZ'
            c.mix_mode = 'AFTER'
    for frame,label in enumerate(labels,1):
        scene.timeline_markers.new(label,frame=frame)
        scene.frame_set(frame)
        changes = {}
        motions = rig.skin()
        for i,side in enumerate(SIDES):
            s = 1-2*i
            if frame in (2,4):
                changes[side[1]] = turn(X,-3)@turn(Y,s*9)
                changes[side[2]] = turn(-rig.bind[side[2]][:3,0],-8)
                if frame==4:
                    for chain in fingers(i):
                        for j,n in enumerate(chain):
                            changes[n] = turn(rig.bind[n][:3,0],[-12,-17,-8][j])
            if frame==5:
                # Calibrated on the actual low vertices, including the toe blend.
                changes[side[6]] = turn(X,[11.9296,11.3939][i])
                changes[side[7]] = turn(X,-12)
        for b in arm.pose.bones:
            name = b.name
            B = rig.bind[name]
            P = rig.parent[name]
            local = np.eye(4)
            if frame==3:
                local = np.linalg.inv(B)@np.linalg.inv(motions[P] if P else np.eye(4))@rig.art[name]
                local[:3,3] *= .001
                if name!=PELVIS:
                    assert np.linalg.norm(local[:3,3])<1e-7, name
                    local[:3,3] = 0.
            elif name in changes:
                local[:3,:3] = B[:3,:3].T@changes[name]@B[:3,:3]
            elif frame==5 and name==PELVIS:
                # Translate the pelvis so the MTP pivot remains on its world line.
                local[:3,3] = B[:3,:3].T@((np.eye(3)-turn(X,12))@np.array([0,-85.5,-55]))*.001
            b.rotation_mode = 'QUATERNION'
            b.matrix_basis = Matrix(local)
            b.keyframe_insert(data_path='rotation_quaternion',frame=frame,group=name)
            if name==PELVIS:
                b.keyframe_insert(data_path='location',frame=frame,group=name)
            for c in b.constraints:
                c.influence = 0. if frame==3 else .5
                c.keyframe_insert(data_path='influence',frame=frame)
        key = body.data.shape_keys.key_blocks[CORRECTION]
        key.value = float(frame==3)
        key.keyframe_insert(data_path='value',frame=frame)
    for obj in (arm,body.data.shape_keys):
        action = obj.animation_data.action
        action.name = '2A | pose references' if obj==arm else '2A | reference correction'
        for fc in action.layers[0].strips[0].channelbags[0].fcurves:
            for point in fc.keyframe_points:
                point.interpolation = 'CONSTANT'
    scene.frame_set(1)


def export(fbx):
    scene = bpy.context.scene
    arm,body = bpy.data.objects[RIG],bpy.data.objects[BODY]
    scene.frame_set(1)
    if list(body.data.shape_keys.key_blocks.keys())!=['Basis',CORRECTION]:
        raise ValueError('Unexpected body shapes. Review before exporting.')
    body.shape_key_clear()
    bpy.ops.object.select_all(action='DESELECT')
    for o in scene.objects:
        if o==arm or o.type=='MESH':
            o.hide_set(False)
            o.select_set(True)
    bpy.context.view_layer.objects.active = arm
    bpy.context.view_layer.update()
    assert len(bpy.context.selected_objects)==11
    result = bpy.ops.export_scene.fbx(filepath=str(fbx),use_selection=True,
        object_types={'ARMATURE','MESH'},use_mesh_modifiers=False,add_leaf_bones=False,
        bake_anim=False,path_mode='COPY',embed_textures=True,axis_forward='-Z',axis_up='Y',
        apply_scale_options='FBX_SCALE_ALL')
    if 'FINISHED' not in result:
        raise RuntimeError(result)


def surface_signature(o):
    """Invariant data, including the original six eyelid targets in Head local space."""
    m = o.data
    digest = hashlib.sha256()
    for part in (read(m.loops,'vertex_index',1,'i4'), read(m.polygons,'material_index',1,'i4'),
                 read(m.polygons,'loop_start',1,'i4')):
        digest.update(part.tobytes())
    for layer in m.uv_layers:
        digest.update(read(layer.data,'uv',2).tobytes())
    if o.name=='Head':
        assert len(m.shape_keys.key_blocks)==7
        for key in m.shape_keys.key_blocks:
            digest.update(key.name.encode())
            digest.update(read(key.data,'co').tobytes())
    return len(m.vertices), m.has_custom_normals, tuple(m.materials.keys()), digest.hexdigest()


def build(path, dst, python):
    if hashlib.sha256(path.read_bytes()).hexdigest()!=SOURCE_SHA:
        raise ValueError('The measurements are calibrated for the audited v9 source')
    bpy.ops.wm.open_mainfile(filepath=str(path),load_ui=False,use_scripts=False)
    scene = bpy.context.scene
    objects = bpy.data.objects
    for name in ('Display_Base','Studio ground'):
        bpy.data.objects.remove(objects[name],do_unlink=True)
    for obj in list(scene.objects):
        if obj.type in ('LIGHT','CAMERA'):
            bpy.data.objects.remove(obj,do_unlink=True)
    body,head,arm = (objects[n] for n in [BODY,'Head','Raphtalia.Rig'])
    original = {o.name:world(o) for o in scene.objects if o.type=='MESH'}
    signatures = {n:surface_signature(objects[n]) for n in original}
    eyes = np.array([original['Eye.'+s].mean(0) for s in 'LR'])
    rig = Rig(eyes)
    head_matrix = np.array(head.matrix_world)
    head.parent = None
    set_skin(body,*fit_body(original[BODY],body,eyes,python))
    for name in ('Hair.Back','Hair.Side.L','Hair.Side.R'):
        o = objects[name]
        old = weights(o)
        p = original[name]
        if name=='Hair.Side.R':
            M = rig.skin()[HEAD]
            local = (p-M[:3,3])@M[:3,:3]
            lock = smooth((-local[:,0]-77)/103)*smooth((1392-local[:,2])/58)
            weights_for_lock = {'lock.R':lock, HEAD:1-lock}
        else:
            chest = .48*old['chest']
            weights_for_lock = {CHEST:chest,HEAD:1-chest}
        set_skin(o,*inverse_skin(rig,p,weights_for_lock))
    replace_bones(arm,rig)
    bpy.context.view_layer.update()
    head.parent,head.parent_type,head.parent_bone = arm,'BONE',HEAD
    head.matrix_parent_inverse = Matrix.Identity(4)
    bpy.context.view_layer.update()
    head.matrix_world = Matrix(np.diag([.001,.001,.001,1])@np.linalg.inv(rig.skin()[HEAD])@
                               np.diag([MM,MM,MM,1])@head_matrix)
    bpy.context.view_layer.update()
    poses(arm,rig,body)
    for frame in (1,5):
        scene.frame_set(frame)
        evaluated = body.evaluated_get(bpy.context.evaluated_depsgraph_get())
        feet = read(evaluated.data.vertices,'co')*1000
        for sign in (1,-1):
            shoe = feet[(feet[:,0]*sign>0)&(feet[:,2]<70)]
            heel = shoe[shoe[:,1]>17,2].min()
            print('Support mm',frame,sign,'min',shoe[:,2].min(),'heel',heel)
            assert abs(shoe[:,2].min())<.01
            assert abs(heel)<.01 if frame==1 else heel>20
    scene.frame_set(3)
    deps = bpy.context.evaluated_depsgraph_get()
    for name,p in original.items():
        o = objects[name].evaluated_get(deps)
        actual = world(o)*1000/MM
        err = np.linalg.norm(actual-p,axis=1)
        print('Author mm',name,len(p),'p99',np.percentile(err,99),'max',err.max())
        assert err.max()<.05, name
    scene.frame_set(1)
    assert signatures=={n:surface_signature(objects[n]) for n in original}
    print('Invariant vertices, topology, materials, UV, normal layers and eyelid keys',sum(len(p) for p in original.values()))
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.length_unit = 'METERS'
    from views import studio
    studio(1350,1.)
    scene.render.filepath = '//Detailed-preview.png'
    for o in scene.objects:
        if o.type in ('CAMERA','LIGHT'):
            o.hide_set(True)
    for area in bpy.context.screen.areas:
        if area.type=='VIEW_3D':
            space = area.spaces.active
            space.region_3d.view_location = (0,0,.82)
            space.region_3d.view_distance = 2.55
            space.region_3d.view_rotation = Vector((-.32,1,-.07)).to_track_quat('-Z','Y')
            space.region_3d.view_perspective = 'ORTHO'
            space.shading.color_type = 'TEXTURE'
            space.overlay.show_relationship_lines = False
    bpy.ops.object.select_all(action='DESELECT')
    arm.select_set(True)
    arm['Source SHA256'] = SOURCE_SHA
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(dst),compress=True,relative_remap=False)


if __name__=='__main__':
    mode,src,directory,*extra = sys.argv[sys.argv.index('--')+1:]
    src = Path(src).resolve()
    dst = Path(directory).resolve()
    dst.mkdir(parents=True,exist_ok=True)
    blend,fbx = [dst/('Detailed_2A.'+ext) for ext in ('blend','fbx')]
    if mode=='build':
        if blend.exists() or fbx.exists():
            raise FileExistsError('Keep edited work safe. Choose a new output directory.')
        build(src,blend,*extra)
        src = blend
    elif mode!='export' or fbx.exists():
        raise ValueError('Use build or export into a fresh destination.')
    bpy.ops.wm.open_mainfile(filepath=str(src),load_ui=False,use_scripts=False)
    export(fbx)
