"""Cycles inspection of recorded FBX poses. Run in Blender on Detailed_4A.blend."""
from pathlib import Path
import sys

import bpy
from mathutils import Matrix, Quaternion, Vector
import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'detailed_4b'))
from view_render import Check, setup, views, angles, basis, TO_BLENDER

HALF = .018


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
    bpy.ops.mesh.primitive_cube_add(size=2*HALF)
    cube = bpy.context.object
    mat = bpy.data.materials.new('36 mm')
    if mat.node_tree is None:
        mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get('Principled BSDF')
    bsdf.inputs['Base Color'].default_value = (.006, .245, .48, 1.)
    bsdf.inputs['Roughness'].default_value = .28
    bsdf.inputs['Metallic'].default_value = .23
    cube.data.materials.append(mat)
    return cam, cube


def heatmap(base):
    """Color the visible surface by analytic distance. No vertex interpolation."""
    mat = base.copy()
    nodes, link = mat.node_tree.nodes, mat.node_tree.links.new
    out = next(n for n in nodes if n.type == 'OUTPUT_MATERIAL' and n.is_active_output)
    shader = out.inputs['Surface'].links[0].from_socket
    geom = nodes.new('ShaderNodeNewGeometry')
    # Distance in the unscaled box frame. The positive part accounts for
    # edges and corners. Test the interior separately, since its norm is zero.
    offset = nodes.new('ShaderNodeVectorMath')
    offset.operation = 'SUBTRACT'
    link(geom.outputs['Position'], offset.inputs[0])
    xyz = nodes.new('ShaderNodeCombineXYZ')
    axes = []
    for i in range(3):
        dot = nodes.new('ShaderNodeVectorMath')
        dot.operation = 'DOT_PRODUCT'
        link(offset.outputs[0], dot.inputs[0])
        axes.append(dot.inputs[1])
        link(dot.outputs['Value'], xyz.inputs[i])
    absolute = nodes.new('ShaderNodeVectorMath')
    absolute.operation = 'ABSOLUTE'
    link(xyz.outputs[0], absolute.inputs[0])
    diff = nodes.new('ShaderNodeVectorMath')
    diff.operation = 'SUBTRACT'
    link(absolute.outputs[0], diff.inputs[0])
    diff.inputs[1].default_value = (HALF, HALF, HALF)
    pos = nodes.new('ShaderNodeVectorMath')
    pos.operation = 'MAXIMUM'
    link(diff.outputs[0], pos.inputs[0])
    pos.inputs[1].default_value = (0., 0., 0.)
    dist = nodes.new('ShaderNodeVectorMath')
    dist.operation = 'LENGTH'
    link(pos.outputs[0], dist.inputs[0])
    coords = nodes.new('ShaderNodeSeparateXYZ')
    link(diff.outputs[0], coords.inputs[0])
    inside = coords.outputs[0]
    for i in [1,2]:
        maximum = nodes.new('ShaderNodeMath')
        maximum.operation = 'MAXIMUM'
        link(inside, maximum.inputs[0])
        link(coords.outputs[i], maximum.inputs[1])
        inside = maximum.outputs[0]
    for threshold, color in [(.00115,(.02,1.,.32,1.)), (.0002,(1.9,.51,.01,1.)), (0.,(1.9,.006,.07,1.))]:
        near = nodes.new('ShaderNodeMath')
        near.operation = 'LESS_THAN'
        link(dist.outputs['Value'] if threshold else inside, near.inputs[0])
        near.inputs[1].default_value = threshold
        paint = nodes.new('ShaderNodeEmission')
        paint.inputs[0].default_value = color
        mix = nodes.new('ShaderNodeMixShader')
        link(near.outputs[0], mix.inputs[0])
        link(shader, mix.inputs[1])
        link(paint.outputs[0], mix.inputs[2])
        shader = mix.outputs[0]
    link(shader, out.inputs['Surface'])
    return mat, offset.inputs[1], axes


def render(stream, audit, out, ticks):
    body, arm = setup()
    check = Check(body, audit)
    scene = bpy.context.scene
    cam, cube = studio(scene)
    regular = body.data.materials[0]
    paint, center, axes = heatmap(regular)
    frames = np.memmap(stream, mode='r', dtype='<f4').reshape(-1, 67*16+7)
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
    for t in ticks:
        frame = frames[t]
        p, error = check.pose(out/(prefix+'.txt'), frame[:-4])
        count = len(p)
        head, x, y, palm = basis(arm)
        rot = np.array([-x, y, palm]).T
        local = (p - 1000*np.array(head)) @ rot
        assert np.abs(local).max() < 320
        position = frame[-7:-4].astype(float)
        a,b,c,w = frame[-4:]
        assert abs(np.linalg.norm(frame[-4:])-1.) < 1.e-5 and position.any()
        rotation = TO_BLENDER @ np.array(Quaternion((w,a,b,c)).normalized().to_matrix())
        cube.location = center.default_value = TO_BLENDER @ position
        cube.rotation_euler = Matrix(rotation).to_euler()
        for socket, direction in zip(axes, rotation.T):
            socket.default_value = direction
        local_center = (TO_BLENDER @ position - np.array(head)) @ rot * 1000
        local_axes = rotation.T @ rot
        # Cross-check the local viewer frame against the actual object.
        transformed = (local-local_center) @ local_axes.T
        gap = np.abs(transformed) - 1000*HALF
        nearest = np.linalg.norm(np.maximum(gap, 0.), axis=1) + np.minimum(gap.max(1), 0.)
        bpy.context.view_layer.update()
        actual = np.array([(cube.matrix_world @ x.co)[:] for x in cube.data.vertices])
        assert np.abs(np.abs((actual-cube.location[:]) @ rotation) - HALF).max() < 1.e-6
        ratio = np.max(check.lengths(p)/np.maximum(check.rest, 1.e-8), axis=1)
        stretch = np.digitize(ratio, [1.5, 2., 3.]).astype('u1')
        area, worst, minimum = check.compression(p)
        np.savez(out/f'{prefix}_{t}.npz', tri=check.faces, stretch=stretch,
                 area=area, worst=worst, minimum=minimum,
                 points=np.rint(100*local).astype('<i2'), center=local_center, axes=local_axes,
                 nearest=nearest.min(), error=error, world=position*1000)
        print(prefix, t, 'vertices', count, 'max deviation (mm)', error, flush=True)
        def save(name, focus, d, up, width):
            cam.data.ortho_scale = width
            cam.data.clip_end = width*2
            cam.location = focus + d*width
            cam.rotation_euler = Matrix([up.cross(d), up, d]).transposed().to_euler()
            scene.render.filepath = str(out/f'{prefix}_{t}_{name}.webp')
            bpy.ops.render.render(write_still=True)
        for mapped in (False, True):
            cube.hide_render = mapped
            body.data.materials[0] = paint if mapped else regular
            for name, *params in angles(arm, prefix == 'frames'):
                save(('map_' if mapped else '') + name, *params)
            if not mapped and prefix == 'frames':
                save('wide', Vector((.12,-.08,1.17)), Vector((.53,-.85,0)).normalized(),
                     Vector((0,0,1)), 1.08)


if __name__ == '__main__':
    stream, audit, out, *ids = sys.argv[sys.argv.index('--')+1:]
    render(Path(stream), Path(audit), Path(out).resolve(), list(map(int, ids)))
