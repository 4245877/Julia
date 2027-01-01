"""Save a new scene and export only after reopening. Keep all original UV loops."""
from pathlib import Path
import sys, hashlib
import numpy as np
import bpy

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'detailed_3v'))
from contacts import geometry, evaluated, BODY, RIG, REFERENCE
from model import source, signatures, export, read
from prepare import write_weights


def extend(o,ids,new,orig):
    m=o.data
    n=len(m.vertices)
    nf=len(m.polygons)
    k=len(m.loops)
    tri,mat=geometry(o)
    mask=(mat==0)&np.isin(tri,ids).all(1)
    assert np.array_equal(tri[mask],ids[orig['tri']])
    order=read(m.loop_triangles,'loops',3,'i4')[mask]
    assert len(np.unique(order))==order.size
    newids=np.r_[ids,np.arange(n,n+len(new['x'])-len(ids))]
    vi=read(m.loops,'vertex_index',1,'i4')
    vi[order]=newids[new['tri'][:len(order)]]
    added=new['tri'][len(order):]
    corners=np.r_[vi,newids[added].ravel()].astype('i4')
    starts=np.r_[read(m.polygons,'loop_start',1,'i4'),k+3*np.arange(len(added))].astype('i4')
    uv=read(m.uv_layers.active.data,'uv',2)
    # v9 uses many small UV islands. Reuse a nearby skin triangle inside its island
    # for each new inner triangle. Never interpolate across unrelated atlas tiles.
    old=orig['x'][orig['tri']].mean(1)
    centers=new['x'][added].mean(1)
    near=np.array([np.argmin(((old-c)**2).sum(1)) for c in centers])
    tiles=uv[order[near]]
    uv=np.vstack([uv,(.8*tiles+.2*tiles.mean(1,keepdims=True)).reshape(-1,2)])
    normal=read(m.attributes['custom_normal'].data,'value',2,'i2')
    region=read(m.attributes['Source part index'].data,'value',1,'i4')
    parts=read(m.loop_triangles,'polygon_index',1,'i4')[mask][near]
    materials=read(m.polygons,'material_index',1,'i4')
    points=np.vstack([read(m.vertices,'co'),np.zeros((len(newids)-len(ids),3),'f4')])
    points[newids]=new['x']*.001
    # Rebuild edge indices after the seam fan splits. Transfer both edge flags by endpoints.
    def edge_keys():
        e=np.sort(read(m.edges,'vertices',2,'i4'),axis=1)
        return e[:,0].astype('i8')*1000000+e[:,1]
    flags={name:edge_keys()[read(m.attributes[name].data,'value',1,'?')] for name in ('uv_seam','sharp_edge')}
    texture=m.uv_layers.active.name
    m.clear_geometry()
    m.vertices.add(len(points))
    m.vertices.foreach_set('co',points.ravel())
    m.loops.add(len(corners))
    m.loops.foreach_set('vertex_index',corners)
    m.polygons.add(len(starts))
    m.polygons.foreach_set('loop_start',starts)
    m.polygons.foreach_set('material_index',np.r_[materials,np.zeros(len(added),'i4')])
    m.polygons.foreach_set('use_smooth',np.ones(len(starts),'?'))
    m.update(calc_edges=True)
    def put(name,kind,domain,val):
        attr=m.attributes.get(name) or m.attributes.new(name,kind,domain)
        attr.data.foreach_set('value',val.ravel())
    for name,flag in flags.items():
        put(name,'BOOLEAN','EDGE',np.isin(edge_keys(),flag))
    put('Source part index','INT','FACE',np.r_[region,region[parts]])
    layer=m.uv_layers.get(texture) or m.uv_layers.new(name=texture,do_init=False)
    layer.data.foreach_set('uv',uv.ravel())
    put('custom_normal','INT16_2D','CORNER',np.vstack([normal,np.zeros((3*len(added),2),'i2')]))
    m.update()
    assert not m.validate(clean_customdata=False)
    assert len(m.polygons)==nf+len(added) and m.has_custom_normals
    assert np.array_equal(read(m.uv_layers.active.data,'uv',2),uv)
    assert np.array_equal(read(m.attributes['custom_normal'].data,'value',2,'i2')[:k],normal)
    return newids,points


def build(folder,tag,dst):
    s=bpy.context.scene
    s.frame_set(1)
    assert hashlib.sha256(Path(bpy.data.filepath).read_bytes()).hexdigest()=='95fc511006393988bb06077b1e549e3706fbf5b4a24d65c06ae205042aaa464a'
    assert not dst.exists()
    o=bpy.data.objects[BODY]
    arm=bpy.data.objects[RIG]
    old=source(o)
    sign=signatures()
    orig=np.load(folder/'surface.npz')
    new=np.load(folder/(tag+'-data.npz'))
    ids=new['ids']
    n=len(old['x'])
    assert np.array_equal(old['x'][ids],orig['x'])
    cols=[old['names'].index(k) for k in new['names']]
    changed=np.flatnonzero((new['w'][:len(ids)]!=orig['w']).any(1))
    assert (orig['x'][changed,0]>0).all()
    assert np.allclose(old['w'][ids[changed]][:,cols].sum(1),1.)
    s.frame_set(3)
    ref=evaluated(o)
    matrices=np.array([np.array(arm.pose.bones[k].matrix@arm.data.bones[k].matrix_local.inverted())[:3]
                       for k in old['names']])
    s.frame_set(1)
    key=o.data.shape_keys
    author=read(key.key_blocks[REFERENCE].data,'co')
    action=key.animation_data.action
    slot=key.animation_data.action_slot
    if tag in ('split','tight'):
        o.shape_key_clear()
        newids,points=extend(o,ids,new,orig)
        o.shape_key_add(name='Basis',from_mix=False)
        o.shape_key_add(name=REFERENCE,from_mix=False)
        key=o.data.shape_keys
        key.animation_data_create()
        key.animation_data.action=action
        key.animation_data.action_slot=slot
    else:
        newids=ids
        points=read(o.data.vertices,'co')
    if not o.vertex_groups:
        for name in old['names']:
            o.vertex_groups.new(name=name)
    assert old['names']==list(o.vertex_groups.keys())
    w=np.zeros((len(points),len(old['names'])),'f4')
    w[:n]=old['w']
    update=np.r_[changed,np.arange(len(ids),len(newids))]
    v=newids[update]
    w[v]=0
    w[np.ix_(v,cols)]=new['w'][update]
    write_weights(o,w)
    # Invert the new blend only on frame 3, for the original control points.
    # New walls follow the same hand in the reference. Runtime export contains neither key.
    v=ids[np.union1d(changed,np.flatnonzero((new['x'][:len(ids)]!=orig['x']).any(1)))]
    transform=(w[v]@matrices.reshape(len(matrices),12)).reshape(-1,3,4)
    author[v]=np.linalg.solve(transform[:,:,:3],(ref[v]*.001-transform[:,:,3])[:,:,None])[:,:,0]
    key.key_blocks[REFERENCE].data.foreach_set('co',np.vstack([author,points[n:]]).ravel())
    o.data.update()
    for image in bpy.data.images:
        if image.packed_file and not image.users:
            image.use_fake_user=True
    now=signatures()
    assert sign[1]==now[1] and all(sign[0][name]==value for name,value in now[0].items() if name!=BODY or tag=='paint')
    print('changed weights',len(v),'new vertices',len(points)-n,'original points moved',np.sum((points[:n]!=(old['x']*.001).astype('f4')).any(1)),flush=True)
    np.savez(dst.with_suffix('.npz'),x=points,w=w,ref=ref,rests=[np.array(b.matrix_local) for b in arm.data.bones])
    dst.with_suffix('.sig').write_text(repr(now),encoding='utf8')
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(dst),compress=True,relative_remap=False)


def check(dst):
    assert Path(bpy.data.filepath).resolve()==dst
    s=bpy.context.scene
    s.frame_set(1)
    data=np.load(dst.with_suffix('.npz'))
    o=bpy.data.objects[BODY]
    assert repr(signatures())==dst.with_suffix('.sig').read_text(encoding='utf8')
    assert np.array_equal(data['rests'],[np.array(b.matrix_local) for b in bpy.data.objects[RIG].data.bones])
    assert np.array_equal(read(o.data.vertices,'co'),data['x']) and np.array_equal(source(o)['w'],data['w'])
    for frame in [1,2,4,5,3]:
        s.frame_set(frame)
        assert o.data.shape_keys.key_blocks[REFERENCE].value==float(frame==3)
    err=np.linalg.norm(evaluated(o)[:len(data['ref'])]-data['ref'],axis=1).max()
    print('Original body points, frame 3 max mm',err,flush=True)
    assert err<.03
    export(dst.with_suffix('.fbx'))


if __name__=='__main__':
    mode,folder,tag,out=sys.argv[sys.argv.index('--')+1:]
    dst=Path(out).resolve()
    if mode=='save':
        build(Path(folder),tag,dst)
    elif mode=='export':
        check(dst)
