"""Cycles inspection of recorded FBX poses. Run in Blender on Detailed_4A.blend."""
import csv
from pathlib import Path
import sys

import bpy
from mathutils import Matrix, Vector, kdtree
import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'detailed_3v'))
from contacts import setup, geometry, evaluated, views
from scene import read, weights
from anatomy import SIDES, fingers

R = .022
TO_BLENDER = np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]])


class Check:
    """Map the left-hand vertices once in Bind. Validate actual FK before each render."""
    def __init__(self, body, directory):
        self.obj = body
        lines = [s.split() for s in (directory/'bones.txt').read_text().splitlines()]
        self.names = [s[0] for s in lines]
        self.correction = np.array([s[1:] for s in lines], float).reshape(67, 4, 4)
        raw = np.dtype([('p','<f4',3), ('ids','<i4',4), ('weight','<f4',4)])
        skin = np.fromfile(directory/'skin.bin', raw, offset=4)
        tri, mat = geometry(body)
        skin_tri = tri[mat == 0]
        w = weights(body)
        names = [n for digit in fingers(0) for n in digit] + [SIDES[0][3]]
        hand = sum(w[n] for n in names) > 0
        faces = skin_tri[hand[skin_tri].any(1)]
        self.ids = np.unique(faces)
        self.faces = np.searchsorted(self.ids, faces).astype('<u2')
        x = read(body.data.vertices,'co')[self.ids]
        tree = kdtree.KDTree(len(skin))
        for i, point in enumerate(skin['p'] @ TO_BLENDER.T):
            tree.insert(point, i)
        tree.balance()
        matches = [tree.find(p) for p in x]
        assert max(m[2] for m in matches) < .000002
        assert len({m[1] for m in matches}) == len(matches)
        self.raw = skin[[m[1] for m in matches]]
        self.p = np.c_[self.raw['p'], np.ones(len(x))]
        bind = 1000*self.raw['p'].astype(float)
        self.rest = self.lengths(bind)
        self.rest_area = self.areas(bind)

    def lengths(self, x):
        q = x[self.faces]
        return np.linalg.norm(q-np.roll(q, 1, axis=1), axis=2)

    def areas(self, x):
        a, b, c = x[self.faces].transpose(1, 0, 2)
        return .5*np.linalg.norm(np.cross(b-a, c-a), axis=1)

    def compression(self, x):
        ratio = np.divide(self.areas(x), self.rest_area, out=np.ones_like(self.rest_area),
                          where=self.rest_area > 0)
        tags = (3-np.digitize(ratio, [.25, .35, .5])).astype('u1')
        return tags, int(ratio.argmin()), float(ratio.min())

    def pose(self, path, frame):
        palette = frame[:-3].reshape(67, 4, 4).transpose(0, 2, 1)
        with path.open('w') as stream:
            for name, delta in zip(self.names, palette @ self.correction):
                print(name, *delta.ravel(), file=stream)
        views.julia_pose(path)
        p = np.einsum('nkij,nk,nj->ni', palette[self.raw['ids'], :3],
                      self.raw['weight'], self.p)
        p = (1000*p @ TO_BLENDER.T) / self.raw['weight'].sum(1, keepdims=True)
        error = np.linalg.norm(evaluated(self.obj)[self.ids] - p, axis=1)
        assert error.max() < .01, error.max()
        return p, error.max()


def studio(scene):
    cam = views.studio(760, 1.)
    scene.render.resolution_x = scene.render.resolution_y = 760
    scene.cycles.samples = 8
    prefs = bpy.context.preferences.addons['cycles'].preferences
    try:
        prefs.compute_device_type = 'OPTIX'
        prefs.refresh_devices()
        if any(d.type == 'OPTIX' for d in prefs.devices):
            for d in prefs.devices:
                d.use = d.type == 'OPTIX'
            scene.cycles.device = 'GPU'
            scene.cycles.samples = 16
    except TypeError:
        pass
    scene.render.film_transparent = False
    scene.render.image_settings.color_mode = 'RGB'
    scene.render.image_settings.file_format = 'WEBP'
    scene.render.image_settings.quality = 95
    scene.world.color = (.44,.48,.54)
    fill = bpy.data.lights.new('Inspection fill','AREA')
    fill.shape, fill.size, fill.energy = 'DISK', .24, .32
    lamp = bpy.data.objects.new('Fill', fill)
    scene.collection.objects.link(lamp)
    lamp.parent = cam
    lamp.location = (-.11, .08, .012)
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=6, radius=R)
    ball = bpy.context.object
    bpy.ops.object.shade_smooth()
    mat = bpy.data.materials.new('22 mm')
    if mat.node_tree is None:
        mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get('Principled BSDF')
    bsdf.inputs['Base Color'].default_value = (.006, .245, .48, 1.)
    bsdf.inputs['Roughness'].default_value = .28
    bsdf.inputs['Metallic'].default_value = .23
    ball.data.materials.append(mat)
    return cam, ball


def heatmap(base):
    """Color the visible surface by analytic distance. No vertex interpolation."""
    mat = base.copy()
    nodes, link = mat.node_tree.nodes, mat.node_tree.links.new
    out = next(n for n in nodes if n.type == 'OUTPUT_MATERIAL' and n.is_active_output)
    shader = out.inputs['Surface'].links[0].from_socket
    geom = nodes.new('ShaderNodeNewGeometry')
    dist = nodes.new('ShaderNodeVectorMath')
    dist.operation = 'DISTANCE'
    link(geom.outputs['Position'], dist.inputs[0])
    for threshold, color in [(.00115,(.02,1.,.32,1.)), (.0002,(1.9,.51,.01,1.)), (0.,(1.9,.006,.07,1.))]:
        near = nodes.new('ShaderNodeMath')
        near.operation = 'LESS_THAN'
        link(dist.outputs['Value'], near.inputs[0])
        near.inputs[1].default_value = R + threshold
        paint = nodes.new('ShaderNodeEmission')
        paint.inputs[0].default_value = color
        mix = nodes.new('ShaderNodeMixShader')
        link(near.outputs[0], mix.inputs[0])
        link(shader, mix.inputs[1])
        link(paint.outputs[0], mix.inputs[2])
        shader = mix.outputs[0]
    link(shader, out.inputs['Surface'])
    return mat, dist.inputs[1]


def basis(arm):
    hand = arm.pose.bones[SIDES[0][3]]
    y = (hand.tail-hand.head).normalized()
    rot = hand.matrix @ hand.bone.matrix_local.inverted()
    y0 = hand.bone.tail_local-hand.bone.head_local
    x = rot.to_3x3() @ y0.cross(Vector((1,0,0))).normalized()
    palm = y.cross(x)
    return hand.head, x, y, palm


def angles(arm, clothed):
    head, x, y, palm = basis(arm)
    focus = head + y*(.075 if clothed else .089) + palm*.020
    for side, d in [('thumb', palm + x*.23 + y*.18), ('edge', -x - palm*.16 + y*.53)]:
        d.normalize()
        right = y.cross(d).normalized()
        yield side, focus, d, d.cross(right), .19 if clothed else .169


def render(stream, audit, out, ticks):
    body, arm = setup()
    check = Check(body, audit)
    scene = bpy.context.scene
    cam, ball = studio(scene)
    regular = body.data.materials[0]
    paint, center = heatmap(regular)
    frames = np.memmap(stream, mode='r', dtype='<f4').reshape(-1, 67*16+3)
    out.mkdir(exist_ok=True, parents=True)
    prefix = stream.stem
    if prefix != 'frames':
        # Bind places the hand near the skirt. Inspect only skin on the free-hand rig.
        clear = bpy.data.materials.new('Hide garments')
        if clear.node_tree is None:
            clear.use_nodes = True
        graph = clear.node_tree
        transparent = graph.nodes.new('ShaderNodeBsdfTransparent')
        target = next(n for n in graph.nodes if n.type == 'OUTPUT_MATERIAL')
        graph.links.new(transparent.outputs[0], target.inputs['Surface'])
        for i in range(1, len(body.data.materials)):
            body.data.materials[i] = clear
        scene.cycles.transparent_max_bounces = 32
    with (out/(prefix+'.csv')).open('w', newline='') as output:
        log = csv.writer(output)
        log.writerow(['frame','vertices','max_error_mm','x_mm','y_mm','z_mm'])
        for t in ticks:
            frame = frames[t]
            p, error = check.pose(out/(prefix+'.txt'), frame)
            count = len(p)
            head, x, y, palm = basis(arm)
            rot = np.array([-x, y, palm]).T
            local = (p - 1000*np.array(head)) @ rot
            assert np.abs(local).max() < 320
            sphere = (TO_BLENDER @ frame[-3:] - np.array(head)) @ rot * 1000
            ratio = np.max(check.lengths(p)/np.maximum(check.rest, 1.e-8), axis=1)
            stretch = np.digitize(ratio, [1.5, 2., 3.]).astype('u1')
            area, worst, minimum = check.compression(p)
            np.savez(out/f'{prefix}_{t}.npz', tri=check.faces, stretch=stretch,
                     area=area, worst=worst, minimum=minimum,
                     points=np.rint(100*local).astype('<i2'), sphere=sphere)
            log.writerow([t, count, round(error, 7), *(frame[-3:].astype(float)*1000).round(4)])
            output.flush()
            print(prefix, t, 'vertices', count, 'max deviation (mm)', error, flush=True)
            ball.location = center.default_value = TO_BLENDER @ frame[-3:]
            empty = not frame[-3:].any()
            def save(name, focus, d, up, width):
                cam.data.ortho_scale = width
                cam.data.clip_end = width*2
                cam.location = focus + d*width
                cam.rotation_euler = Matrix([up.cross(d), up, d]).transposed().to_euler()
                scene.render.filepath = str(out/f'{prefix}_{t}_{name}.webp')
                bpy.ops.render.render(write_still=True)
            for mapped in (False, True):
                if empty and mapped:
                    continue
                ball.hide_render = empty or mapped
                body.data.materials[0] = paint if mapped else regular
                for name, *params in angles(arm, prefix == 'frames'):
                    save(('map_' if mapped else '') + name, *params)
                if not mapped and prefix == 'frames':
                    save('wide', Vector((.12,-.08,1.17)), Vector((.53,-.85,0)).normalized(),
                         Vector((0,0,1)), 1.08)


if __name__ == '__main__':
    stream, audit, out, *ids = sys.argv[sys.argv.index('--')+1:]
    render(Path(stream), Path(audit), Path(out).resolve(), list(map(int, ids)))
