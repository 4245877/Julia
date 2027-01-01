"""Disposable local experiment. Paint only existing influences on the right pleat."""
from pathlib import Path
import hashlib
import sys
import bpy
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent))
from contacts import tree, geometry, evaluated, BODY, RIG, REFERENCE
from model import source, signatures, export, read
from prepare import write_weights

def paint(obj):
    data=source(obj)
    x,w=data['x'],data['w']
    tri,mat=geometry(obj)
    root,twist=[data['names'].index(n) for n in ('root.x_01','thigh_twist.r_013')]
    only=np.setdiff1d(tri[mat==3],tri[mat!=3])
    # Ellipsoid in bind mm. Upper pole at 849, zero at the boundary.
    r2=(((x[only]-[-174,-49,786])/[58,96,63])**2).sum(1)
    ok=(r2<1)&(w[only,twist]>0)&(w[only,root]>0)
    v=only[ok]
    legs=tree(x.tolist(),tri[mat==4])
    distance=np.array([legs.find_nearest(x[i])[3] for i in v])
    u=np.clip((distance-12)/24,0,1)
    fraction=.50*(1-r2[ok])**2*u*u*(3-2*u)
    delta=w[v,twist]*fraction
    new=w.copy()
    new[v,twist]-=delta
    new[v,root]+=delta
    changed=np.flatnonzero(np.any(new!=w,axis=1))
    assert len(changed) and (x[changed,2]<850).all() and not np.intersect1d(changed,tri[mat!=3]).size
    assert np.array_equal(w>0,new>0) and (new>0).sum(1).max()<=4 and np.allclose(new.sum(1),1)
    return data,new,changed

def main(work,mode):
    s=bpy.context.scene
    arm,obj=bpy.data.objects[RIG],bpy.data.objects[BODY]
    dst=work/'patch.blend'
    s.frame_set(1)
    if mode=='paint':
        assert Path(bpy.data.filepath).resolve()==work/'local-test.blend' and not dst.exists()
        assert hashlib.sha256((work/'local-test.blend').read_bytes()).hexdigest()=='95fc511006393988bb06077b1e549e3706fbf5b4a24d65c06ae205042aaa464a'
        data,new,v=paint(obj)
        (work/'before.txt').write_text(repr(signatures()),encoding='utf8')
        s.frame_set(3)
        ref=evaluated(obj)
        transforms=np.array([np.array(arm.pose.bones[n].matrix@arm.data.bones[n].matrix_local.inverted())[:3]
                             for n in obj.vertex_groups.keys()])
        s.frame_set(1)
        blend=(new[v]@transforms.reshape(len(transforms),12)).reshape(-1,3,4)
        key=obj.data.shape_keys.key_blocks[REFERENCE]
        corrected=read(key.data,'co')
        rhs=ref[v]*.001-blend[:,:,3]
        corrected[v]=np.linalg.solve(blend[:,:,:3],rhs[:,:,None])[:,:,0]
        key.data.foreach_set('co',corrected.ravel())
        write_weights(obj,new)
        obj.data.update()
        np.savez(work/'patch.npz',w=new,v=v,ref=ref,delta=np.abs(new-data['w']).max(),
                 rests=[np.array(b.matrix_local) for b in arm.data.bones])
        for image in bpy.data.images:
            if image.packed_file and not image.users:
                image.use_fake_user=True
        bpy.context.preferences.filepaths.save_version=0
        bpy.ops.wm.save_as_mainfile(filepath=str(dst),compress=True,relative_remap=False)
    elif mode=='export':
        assert Path(bpy.data.filepath).resolve()==dst
        data=np.load(work/'patch.npz')
        assert np.array_equal(data['w'],source(obj)['w'])
        assert np.array_equal(data['rests'],[np.array(b.matrix_local) for b in arm.data.bones])
        assert repr(signatures())==(work/'before.txt').read_text(encoding='utf8')
        for frame in [1,2,4,5,3]:
            s.frame_set(frame)
            assert obj.data.shape_keys.key_blocks[REFERENCE].value==float(frame==3)
        err=np.linalg.norm(evaluated(obj)-data['ref'],axis=1).max()
        assert err<.03
        print('modified',len(data['v']),'max delta',data['delta'],'frame 3 error mm',err,flush=True)
        export(dst.with_suffix('.fbx'))
    else:
        raise ValueError(mode)

if __name__=='__main__':
    work,mode=sys.argv[sys.argv.index('--')+1:]
    main(Path(work).resolve(),mode)
