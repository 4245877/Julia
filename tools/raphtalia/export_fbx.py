"""Воспроизводимый экспорт подготовленной сцены Raphtalia в FBX. Сцена не сохраняется.

blender --background --factory-startup --python export_fbx.py -- <сцена.blend> <результат.fbx> <эталон.fbx>

Эталон (поставляемый Raphtalia_prepared.fbx) только читается: из него берётся порядок корневых
объектов. Blender 5.x сортирует их по имени, а bodyRigFingerprint() зависит от порядка узлов.
Объекты, которых в эталоне нет, экспортируются последними.
"""
import os
import sys

import bpy
from bpy_extras.io_utils import axis_conversion
from io_scene_fbx import export_fbx_bin, parse_fbx


class Report:
    def report(self, kind, text):
        print(kind, text)


def root_order(reference):
    root, _ = parse_fbx.parse(reference)
    section = {e.id: e for e in root.elems}
    models = {e.props[0]: e.props[1].split(b'\0')[0].decode() for e in section[b'Objects'].elems if e.id == b'Model'}
    rank = {}
    for link in section[b'Connections'].elems:
        if link.props[2] == 0 and link.props[1] in models:
            rank.setdefault(models[link.props[1]], len(rank))
    return rank


def export(output, reference, bake_anim=True):
    if os.path.exists(output) and os.path.samefile(output, reference):
        sys.exit('Результат не должен перезаписывать эталон')
    rank = root_order(reference)
    rig = next(o for o in bpy.data.objects if o.type == 'ARMATURE')
    objects = [rig] + [o for o in bpy.data.objects if o.type == 'MESH' and o.find_armature() == rig]
    objects.sort(key=lambda o: (rank.get(o.name, len(rank)), o.name))
    print('Вне эталона:', [o.name for o in objects if o.name not in rank],
          '| нет в сцене:', sorted(set(rank) - {o.name for o in objects}))

    # В сцене на выход материала подключён предпросмотр Emission; FBX-экспортёр читает текстуру
    # только у Principled, соединённого с Material Output.
    for material in {s.material for o in objects for s in o.material_slots if s.material}:
        nodes = material.node_tree.nodes
        shader = next((n for n in nodes if n.type == 'BSDF_PRINCIPLED'), None)
        surface = next((n for n in nodes if n.type == 'OUTPUT_MATERIAL'), None)
        if shader and surface:
            material.node_tree.links.new(shader.outputs['BSDF'], surface.inputs['Surface'])

    bpy.context.view_layer.update()
    result = export_fbx_bin.save_single(
        Report(), bpy.context.scene, bpy.context.evaluated_depsgraph_get(), output,
        global_matrix=axis_conversion(to_forward='-Z', to_up='Y').to_4x4(), axis_forward='-Z', axis_up='Y',
        apply_unit_scale=True, apply_scale_options='FBX_SCALE_ALL', context_objects=objects,
        object_types={'ARMATURE', 'MESH'}, use_mesh_modifiers=False, mesh_smooth_type='OFF',
        use_mesh_edges=False, use_tspace=False, add_leaf_bones=False, use_armature_deform_only=True,
        path_mode='RELATIVE', embed_textures=False, bake_anim=bake_anim, bake_anim_use_all_bones=True,
        bake_anim_use_nla_strips=False, bake_anim_use_all_actions=True, bake_anim_force_startend_keying=True,
        bake_anim_step=.25, bake_anim_simplify_factor=0)
    print('EXPORT', result, output)


if __name__ == '__main__':
    scene, output, reference = (os.path.abspath(p) for p in sys.argv[sys.argv.index('--') + 1:])
    bpy.ops.wm.open_mainfile(filepath=scene, load_ui=False, use_scripts=False)
    export(output, reference)
