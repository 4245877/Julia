"""Read-only validation of source files, unchanged channels and sampled motion."""
from pathlib import Path
import sys, zipfile, hashlib
import numpy as np
from measure import table

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'detailed_2b'))
from check_export import signature, BinaryFBX, clean_name

B=Path('deliverables/Detailed-3B/Detailed_3B.fbx')
Z=Path('deliverables/Detailed-3V/Measurements.zip')


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def originals(work):
    archive=zipfile.ZipFile(Z)
    sums={n:sha for sha,n in [line.split('  ',1) for line in archive.read('resources.sha256').decode().splitlines()]}
    for file in (B,B.with_suffix('.blend'),Path('build/vs-release/tools/julia_detailed_2a.exe')):
        assert digest(file)==sums[str(file)],file
        print(file,digest(file))
    for file in (work/'cyclesB').glob('*.f32'):
        assert digest(file)==sums['cyclesB\\'+file.name]
    print('Archived 3V cycles checked')


def payload(path):
    doc=BinaryFBX(path)
    o=next(n for n in doc.root('Objects').children if n.name=='Geometry' and n.props[2]=='Mesh' and clean_name(n.props[1])=='Raphtalia.Body')
    uv=o.child('LayerElementUV')
    return (o.value('PolygonVertexIndex'),o.child('LayerElementMaterial').value('Materials'),
            uv.value('UV').reshape(-1,2)[uv.value('UVIndex')],o.child('LayerElementNormal').value('Normals').reshape(-1,3)[o.child('LayerElementNormal').value('NormalsIndex')],
            o.value('Vertices').reshape(-1,3))


def check_fbx(work,asset):
    a,b=signature(B)
    c,d=signature(asset)
    name='Raphtalia.Body'
    assert a.keys()==c.keys() and b.keys()==d.keys()
    assert {k for k in a if a[k]!=c[k]}=={(name,k) for k in ['polygons','Materials','UV','UVIndex']}
    assert len(a['images'])==13
    changed={k for k in b if b[k]!=d[k]}
    source=np.load(work/'B/surface.npz')
    permitted={(name,'vertices'),(name,'normal')}|{((name,n),'weights') for n in source['names'] if '.l_' in n}
    assert changed<=permitted,changed-permitted
    p,m,u,n,x=payload(B)
    pp,mm,uu,nn,xx=payload(asset)
    assert np.array_equal(m,mm[:len(m)]) and (mm[len(m):]==0).all()
    assert np.array_equal(u,uu[:len(u)])
    v=np.where(p<0,-1-p,p)
    hand=source['ids'][source['x'][:,0]>0]
    protected=~np.isin(v,hand)
    assert np.array_equal(p[protected],pp[:len(p)][protected])
    moved=np.where((x!=xx[:len(x)]).any(1))[0]
    assert not len(np.setdiff1d(moved,hand))
    err=np.linalg.norm(n-nn[:len(n)],axis=1)
    print('FBX control points moved',len(moved),'new',len(xx)-len(x),'added skin faces',len(mm)-len(m))
    print('13 images, eyelids, binds, material IDs, original corner UV unchanged')
    print('Normal deltas outside left hand',err[protected].max(),(err[protected]>1.e-5).sum(),
          'inside',err[~protected].max(),(err[~protected]>1.e-5).sum())
    assert err[protected].max()<1.e-5
    face=np.r_[0,np.cumsum((p<0)[:-1])]
    rim=np.unique(v[np.isin(face,face[np.isin(v,moved)])])
    dist=np.linalg.norm(x-xx[:len(x)],axis=1)
    print('Max change mm',1000*dist.max(),'vertices on affected faces',len(rim),
          'normal delta beyond this ring',err[~np.isin(v,rim)].max())
    assert err[~np.isin(v,rim)].max()==0


def check(work,folder,asset):
    originals(work)
    check_fbx(work,asset)
    out=work/folder
    old,new=[np.load(work/k/'surface.npz') for k in ('B',folder)]
    for key in ('heads','ends','names'):
        assert np.array_equal(old[key],new[key])
    for key in ('w','x','ids'):
        assert np.array_equal(old[key][old['x'][:,0]<0],new[key][new['x'][:,0]<0])
    assert np.array_equal(new['w'],np.load(work/'third/surface.npz')['w'])
    print('Unchanged right hand, finger centers, palm bases, tight vs final weights')
    samples=list((work/'samples').glob('*.txt'))
    assert len(samples)==len(list((out/'controls').glob('*.txt')))==75
    for f in samples:
        assert f.read_bytes()==(out/'controls'/f.name).read_bytes()
    for name in ('motion.csv','reach.csv'):
        same=(work/'reach'/name).read_bytes()
        assert same==(work/'cyclesB'/name).read_bytes()==(out/'reach'/name).read_bytes()
        with zipfile.ZipFile('deliverables/Detailed-3B/Measurements.zip') as ar:
            assert same==ar.read('final/reach/'+name)
    assert len(table(out/'reach/reach.csv'))==76
    print('75 captures, 76 outcomes, motion.csv identical')
    for n in ['bind','oldRest','oldOpen','oldOpp','rest','open','partial','oppose']:
        assert len({(work/k/(n+'.txt')).read_bytes() for k in ('B','W','third',folder)})==1
    print('8 x 4 identical body and finger matrices')
    for f in out.glob('*.txt'):
        assert f.read_bytes()==(work/'third'/f.name).read_bytes()
    baseline={r['pose']:r for r in table(work/'B/blender.csv')}
    assert [(int(baseline[k]['selfL']),int(baseline[k]['selfR']),int(baseline[k]['p03'])) for k in
            ('bind','oldRest','oldOpen','oldOpp')]==[(0,0,0),(213,0,0),(34,0,0),(0,0,64)]
    old=next(r for r in table(work/'B/cpu.csv') if r['pose']=='oldRest' and r['side']=='L')
    assert [int(old[k]) for k in ('majority','strict','folds')]==[57,3,5]
    assert len(table(work/'isolated.csv'))==84
    print('3B direct poses reproduced. 84 single-axis tests.')
    for model in ['B','W',folder]:
        values=table(work/model/'agreement.csv')
        maximum=max(float(r['max_mm']) for r in values)
        print(model,len(values),'Julia vs Blender max mm',maximum)
        assert maximum<.01 and len(values)==(252 if model==folder else 8)
    rows=table(out/'sweep.csv')
    assert len(rows)==605 and all(int(r['selfL'])==int(r['selfR'])==0 for r in rows)
    print('605 samples, 0 pairs, peak step',max(float(r['max_mm']) for r in rows),'mm')
    checks={r['pose']:r for r in table(out/'blender.csv')}
    assert len(checks)==252
    for name,r in checks.items():
        if name.startswith(('axes','idle','reach')) and name.endswith('_on'):
            other=name[:-2]+'off'
            def hits(n):
                return {tuple(sorted((tuple(a),tuple(b)))) for a,b in np.load(out/(n+'.npz'))['hits']}
            assert hits(name)==hits(other)
            assert int(r['p03'])==int(r['p23'])==0
        elif not name.startswith(('axes','idle','reach')):
            assert int(r['selfL'])==int(r['selfR'])==0,name
    for row in table(out/'cpu.csv'):
        assert all(int(row[k])==0 for k in ('majority','strict','folds')),row
    original=table(work/'clothingB/blender.csv')
    assert len(original)==38
    for r in original:
        n=r['pose']
        assert (out/(n+'.txt')).read_bytes()==(work/'clothingB'/(n+'.txt')).read_bytes()
        assert checks[n]['p23']==r['p23']
        if n.endswith('_off'):
            assert checks[n]['p03']==r['p03']
        if n.startswith('wristR'):
            assert checks[n]['p03']==r['p03']
    print('3B vs 4A in 38 snapshots near the hakama checked')
    for key,value in [('static',445),('relaxR314',475),('wristR738',296),('wristR739',306),('wristR740',303),('wristR1229',306)]:
        assert int(checks[key+'_off']['p03'])==value
    print('Matched 3V contacts. No new wrist pairs in asymmetric holdout, Idle or Reach.')


if __name__=='__main__':
    path=Path(sys.argv[1])
    if len(sys.argv)==2:
        originals(path)
    else:
        check(path,sys.argv[2],Path(sys.argv[3]))
