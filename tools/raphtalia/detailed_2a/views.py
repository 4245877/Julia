"""Orthographic inspection renders with recorded projections for bone overlays."""
import csv
import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Matrix, Vector

import numpy as np
from mathutils.bvhtree import BVHTree


def studio(height, scale):
    s = bpy.context.scene
    s.render.engine = 'CYCLES'
    s.cycles.samples = 8 if int(height)>800 else 3
    s.cycles.max_bounces = 3
    s.cycles.use_denoising = True
    s.render.use_persistent_data = True
    s.render.use_compositing = s.render.use_sequencer = False
    s.render.resolution_y,s.render.resolution_x = int(height),int(height)*2//3
    s.render.resolution_percentage = 100
    s.render.image_settings.file_format = 'PNG'
    s.render.image_settings.color_mode = 'RGBA'
    s.render.film_transparent = True
    s.render.use_border = False
    s.view_settings.view_transform = 'AgX'
    s.view_settings.look = 'AgX - Medium High Contrast'
    s.view_settings.exposure = .2
    for o in s.objects:
        if o.type=='LIGHT' or o.name in ('Studio ground','Display_Base'):
            o.hide_render = True
    s.world = bpy.data.worlds.new('Studio')
    s.world.color = (.49,.51,.56)
    for i,(pos,energy,color) in enumerate([
            ((-2,-3,4),340,(1.,.93,.84)),((3,-2,2),165,(.87,.93,1.)),((.6,2,3.5),360,(1.,.88,.8))]):
        light = bpy.data.lights.new(str(i),'AREA')
        o = bpy.data.objects.new('Studio',light)
        s.collection.objects.link(o)
        o.location = Vector(pos)*scale
        light.energy = energy*scale**2
        light.color, light.shape, light.size = color,'DISK',2.1*scale
        o.rotation_euler = (Vector((0,0,scale))-o.location).to_track_quat('-Z','Y').to_euler()
    camera = bpy.data.cameras.new('Orthographic')
    camera.type = 'ORTHO'
    camera.clip_start = .0001
    cam = bpy.data.objects.new('Inspection',camera)
    s.collection.objects.link(cam)
    s.camera = cam
    cam.location = Vector((0,-4,.823))*scale
    cam.rotation_euler = (math.pi/2,0,0)
    camera.ortho_scale = 1.78*scale
    return cam


def landmarks(arm, path):
    """Actual rest frames in Julia axes. These are bone axes, not JointDefinition axes."""
    def vector(v, scale=1):
        return [round(float(c)*scale,6) for c in (v.x,v.z,-v.y)]
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        out = csv.writer(f)
        out.writerow(['bone','parent','length_mm'] +
                     [f'{p}_{c}' for p in ('head_mm','tail_mm','localX','localY','localZ') for c in 'XYZ'])
        for b in arm.data.bones:
            axes = b.matrix_local.to_3x3().col
            assert (axes[1]*b.length-(b.tail_local-b.head_local)).length < .000005, b.name
            out.writerow([b.name,b.parent.name if b.parent else '',round(b.length*1000,5)] +
                         vector(b.head_local,1000) + vector(b.tail_local,1000) +
                         vector(axes[0]) + vector(axes[1]) + vector(axes[2]))


def reference_checks(scene):
    """Measure the two Blender-only demonstrations on the actual skin."""
    body = bpy.data.objects['Raphtalia.Body']
    mesh = body.data
    mesh.calc_loop_triangles()
    triangles = np.empty(len(mesh.loop_triangles)*3,'i4')
    mesh.loop_triangles.foreach_get('vertices',triangles)
    triangles = triangles.reshape(-1,3)

    def positions(frame):
        scene.frame_set(frame)
        obj = body.evaluated_get(bpy.context.evaluated_depsgraph_get())
        p = np.empty(len(mesh.vertices)*3,'f4')
        obj.data.vertices.foreach_get('co',p)
        return p.reshape(-1,3).astype(float)*1000

    def area(p):
        a,b,c = p[triangles].transpose(1,0,2)
        return np.linalg.norm(np.cross(b-a,c-a),axis=1)

    bind,idle,fingers,heel = map(positions,(1,2,4,5))
    for label,p,q in [('fingers',idle,fingers),('heel',bind,heel)]:
        before,after = area(p),area(q)
        print('Blender',label,'area50',np.count_nonzero(abs(after-before)>.5*before))
    for side in (1,-1):
        foot = (bind[:,0]*side>0)&(bind[:,2]<70)
        rear = heel[foot&(bind[:,1]>17),2].min()
        toe = heel[foot&(bind[:,1]<-74),2].min()
        movement = np.linalg.norm((fingers-idle)[idle[:,0]*side>0],axis=1).max()
        print('Side',side,'heel mm',rear,'toe mm',toe,'finger displacement mm',movement)
        assert movement>5 and rear>20 and abs(toe)<.01
    scene.frame_set(1)
    return idle


def overlaps(name):
    # Local test only. Exclude triangles which actually share the cloth seam.
    obj = bpy.data.objects['Raphtalia.Body'].evaluated_get(bpy.context.evaluated_depsgraph_get())
    mesh = obj.data
    mesh.calc_loop_triangles()
    def array(items, key, n, dtype='i4'):
        v = np.empty(n*len(items),dtype)
        items.foreach_get(key,v)
        return v.reshape(-1,n)
    tri = array(mesh.loop_triangles,'vertices',3)
    mat = array(mesh.loop_triangles,'material_index',1).ravel()
    p = array(mesh.vertices,'co',3,'f4')
    points = p.tolist()
    def hits(i,j):
        a,b = tri[mat==i],tri[mat==j]
        trees = [BVHTree.FromPolygons(points,f.tolist(),all_triangles=True) for f in (a,b)]
        return sum(set(a[u]).isdisjoint(b[v]) for u,v in trees[0].overlap(trees[1]))
    print('BVH',name,'leg/hakama',hits(4,3),'kimono/hakama',hits(2,3),flush=True)
    if name=='heel':
        shoes = p[np.unique(tri[mat==4])]
        print('heel pose floor (mm)',1000*shoes[:,2].min(),flush=True)


def julia_pose(path):
    # Apply the measured FK deltas to the Blender bind matrices. The renderer
    # does not supply any IK, automatic corrections, or extra roll.
    convert = Matrix(((1,0,0,0),(0,0,-1,0),(0,1,0,0),(0,0,0,1)))
    deltas = {}
    for row in path.read_text().splitlines():
        fields = row.split()
        vals = list(map(float,fields[1:]))
        mat = Matrix([vals[i:i+4] for i in range(0,16,4)])
        deltas[fields[0]] = convert@mat@convert.transposed()
    for bone in arm.pose.bones:
        for constraint in bone.constraints:
            constraint.mute = True
        rest = bone.bone.matrix_local
        parent = deltas[bone.parent.name] if bone.parent else Matrix.Identity(4)
        bone.matrix_basis = rest.inverted()@parent.inverted()@deltas[bone.name]@rest
    bpy.context.view_layer.update()
    for bone in arm.pose.bones:
        expected = deltas[bone.name]@bone.bone.matrix_local
        assert (bone.matrix.translation-expected.translation).length < .00003, bone.name
        for i in range(3):
            assert (bone.matrix.col[i]-expected.col[i]).length < .00015, bone.name


if __name__=='__main__':
    folder, height, *views = sys.argv[sys.argv.index('--')+1:]
    folder = Path(folder).resolve()
    folder.mkdir(parents=True,exist_ok=True)
    s = bpy.context.scene
    prefs = bpy.context.preferences.addons['cycles'].preferences
    prefs.refresh_devices()
    if any(d.type=='OPTIX' for d in prefs.devices):
        prefs.compute_device_type = 'OPTIX'
        for d in prefs.devices:
            d.use = d.type=='OPTIX'
        s.cycles.device = 'GPU'
    arm = next(o for o in s.objects if o.type=='ARMATURE')
    old = arm.name!='Detailed.2A'
    if not old and 'bind,1,0' in views:
        landmarks(arm, folder/'Bones.csv')
    if not old and 'relaxed,fk,0' in views:
        idle_reference = reference_checks(s)
    scale = .1907/1.65 if old else 1.
    cam = studio(height,scale)
    camera = cam.data
    for arg in views:
        name,frame,angle,*crop = arg.split(',')
        if frame=='fk':
            s.frame_set(1)
            arm.animation_data_clear()
            julia_pose(folder.parent/'julia'/(name+'.txt'))
            if arg=='relaxed,fk,0':
                obj = bpy.data.objects['Raphtalia.Body'].evaluated_get(bpy.context.evaluated_depsgraph_get())
                p = np.empty(idle_reference.size,'f4')
                obj.data.vertices.foreach_get('co',p)
                error = np.linalg.norm(idle_reference-1000*p.reshape(-1,3),axis=1)
                print('Relaxed Blender vs Julia FK on Blender skin, mm',error.mean(),error.max())
                assert error.max()<.5
        else:
            s.frame_set(int(frame))
        az = math.radians(float(angle))
        cx,cy,cz,size = map(float,crop or (0,0,.823,1.78))
        center = Vector((cx,cy,cz))*scale
        camera.ortho_scale = size*scale
        cam.location = center+Vector((math.sin(az),-math.cos(az),0))*4*scale
        cam.rotation_euler = (center-cam.location).to_track_quat('-Z','Y').to_euler()
        bpy.context.view_layer.update()
        def projected(p):
            q = cam.matrix_world.inverted()@(arm.matrix_world@p)
            return [round(.5*s.render.resolution_x + q.x/camera.ortho_scale*int(height),3),
                    round(.5*int(height) - q.y/camera.ortho_scale*int(height),3)]
        if not old:
            overlaps(name)
        points = {b.name:[projected(b.head),projected(b.tail)] for b in arm.pose.bones}
        (folder/(name+'.json')).write_text(json.dumps(points))
        s.render.filepath = str(folder/(name+'.png'))
        bpy.ops.render.render(write_still=True)
