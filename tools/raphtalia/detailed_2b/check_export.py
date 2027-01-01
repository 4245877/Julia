"""Compare FBX payloads by mesh/shape name and check the Julia replay."""
import hashlib
import json
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fbx_audit import BinaryFBX, clean_name


def signature(path):
    fbx = BinaryFBX(path)
    nodes = fbx.root('Objects').children
    parents = {p.props[1]:p.props[2] for p in fbx.root('Connections').children if p.props[0]=='OO'}
    meshes = {n.props[0]:clean_name(n.props[1]) for n in nodes
              if n.name=='Geometry' and n.props[2]=='Mesh'}
    common, variable, textures = {}, {}, []
    def digest(value):
        return hashlib.sha256(value).hexdigest()
    for node in nodes:
        if node.name == 'Video':
            textures.append(digest(node.value('Content')))
        if node.name == 'Deformer' and node.props[2] == 'Cluster':
            mesh = meshes[parents[parents[node.props[0]]]]
            key = (mesh,clean_name(node.props[1]))
            assert (key,'bind') not in common
            common[key,'bind'] = tuple(digest(node.value(k)) for k in
                                        ('Transform','TransformLink','TransformAssociateModel'))
            variable[key,'weights'] = (digest(node.value('Indexes',b'')),digest(node.value('Weights',b'')))
        if node.name != 'Geometry':
            continue
        name = clean_name(node.props[1])
        if node.props[2]=='Shape':
            for key in ['Indexes','Vertices','Normals']:
                common[name,key] = digest(node.value(key))
            continue
        common[name,'polygons'] = digest(node.value('PolygonVertexIndex'))
        for group,key in [('UV','UV'),('UV','UVIndex'),('Material','Materials')]:
            common[name,key] = digest(node.child('LayerElement'+group).value(key))
        normals = node.child('LayerElementNormal').value('Normals')
        assert np.isfinite(normals).all()
        variable[name,'normal'] = digest(normals)
        variable[name,'vertices'] = digest(node.value('Vertices'))
    common['images'] = sorted(textures)
    return common,variable


def normalized(path):
    data = json.loads(path.read_bytes())
    del data['input']
    for mode in ('project_import','source_validation'):
        for mesh in data[mode]['meshes']:
            if 'targets' in mesh:
                targets = mesh['targets']
                assert sorted(t['index'] for t in targets)==list(range(len(targets)))
                for target in targets:
                    del target['index']
                targets.sort(key=lambda target: target['name'])
            if 'morph_target_names' in mesh:
                mesh['morph_target_names'].sort()
    return data


def verify(old,new,work):
    base = signature(old)
    final = signature(new)
    assert final == signature(work/'repeatB/Detailed_2B.fbx')
    assert base[0]==final[0]
    print('Matched topology, material assignment, UV, eyelids, embedded images',len(final[0]['images']))
    changed = [k for k in final[1] if base[1][k]!=final[1][k]]
    print('Changed mesh arrays', [k for k in changed if k[1]!='weights'])
    print('Changed weights on',sorted({k[0][0] for k in changed if k[1]=='weights'}))
    print('Matched bind matrices and repeat weights on',
          sum(k[1]=='weights' for k in final[1]),'clusters')
    for file in ('assimp_audit.json','assimp_morph_audit.json'):
        a = normalized(work/'B'/file)
        b = normalized(work/'repeatB'/file)
        assert a==b
        print(file,'repeat matched by name')
    variants = [work/k/'julia' for k in ('A','B','repeatB')]
    captures = {p.name for p in variants[0].glob('*.txt')}
    assert len(captures)==75
    for folder in variants[1:]:
        assert {p.name for p in folder.glob('*.txt')} == captures
        assert all((variants[0]/n).read_bytes()==(folder/n).read_bytes() for n in captures)
    print('Matched Julia node deltas',len(captures))


if __name__=='__main__':
    verify(*map(Path,sys.argv[1:]))
