"""Publish offline. Geometry is sampled after Julia skinning, before quantization."""
import base64
import csv
import hashlib
import json
from pathlib import Path
import shutil
import sys
import zipfile
import numpy as np
from handmesh import Mesh
from measure import table, areas
import centers

SRC=Path(__file__).resolve().parent
BASE=Path('deliverables/Detailed-3B/Detailed_3B')


def b64(a,fmt='u1'):
    return base64.b64encode(a.astype(fmt).tobytes()).decode('ascii')


def geometry(work):
    meshes={}
    for tag,key in [('A','final'),('B','B'),('W','W'),('D','third')]:
        m=Mesh(work/key)
        x=m.pose('bind')
        sweep=table(m.path/'sweep.csv') if tag=='A' else None
        if sweep:
            frames=np.memmap(m.path/'sweep.bin','<f4',mode='r').reshape(605,len(x),3)
        for s,side in enumerate('LR'):
            if s and tag in 'DW':
                continue
            ids=np.where(m.side==s)[0]
            f=m.tri[m.side[m.tri[:,0]]==s]
            t=np.searchsorted(ids,f)
            assert np.array_equal(ids[t],f)
            ref=areas(x,f)
            colors=np.array([[255,123,85],[86,179,251],[121,227,172],[255,201,77],[201,143,255]])
            wt=m.w[f].mean(1)[:,s*15:s*15+15].reshape(-1,5,3).sum(2)
            color=wt@colors+(1-wt.sum(1,keepdims=True))*[192,192,196]
            rows={}
            meshes[tag+side]=dict(tri=b64(t,'<u2'),color=b64(color.clip(0,255)),frames=rows)

            def add(label,p,hits=None):
                q=m.local(p[ids],s)*[2*s-1,1,1]
                assert np.abs(q).max()<320
                ratio=areas(p,f)/ref
                paint=(ratio>1.5).astype('u1')+2*(ratio<.5).astype('u1')
                count=int((paint>0).sum())
                if hits is not None and len(hits):
                    # BL skin BVH can touch triangles beyond the hand subset near the wrist.
                    members=set(tuple(r) for r in hits.reshape(-1,3))
                    paint[[tuple(r) in members for r in f]]=3
                packed=np.packbits(np.stack((paint//2,paint%2),axis=1).ravel())
                rows[label]=[b64(np.rint(100*q),'<i2'),b64(packed),count]

            if tag=='A':
                for idx,r in enumerate(sweep):
                    if int(r['tick'])%4==0:
                        p=frames[idx][m.order][:,[0,2,1]]*[1000.,-1000.,1000.]
                        add(str(idx),p)
            poses=[] if tag=='D' else ['bind','rest','open','partial','oppose']
            if tag=='B':
                poses+=['oldRest','oldOpen','oldOpp']
            if tag in 'DA' and not s:
                poses+=['jointL19','jointL17','freeL19']
            for name in poses:
                add(name,m.pose(name),np.load(m.path/(name+'.npz'))['hits'])
    return meshes


def expected_images():
    for tag,poses,sides in [('A','bind rest open partial oppose','LR'),('B','bind oldRest oldOpen oldOpp','LR'),
                            ('B','rest open partial oppose','L'),('W','rest open partial oppose','L'),
                            ('C','jointL19 jointL17 freeL19','L'),('D','jointL19 jointL17 freeL19','L')]:
        for pose in poses.split():
            for s in sides:
                for view in ['palm','back','side','edge']:
                    yield f'{tag}_{pose}_{s}_{view}.png'
    for key in ['static','relaxR314','wristR360','wristR739']:
        for pose in ['off','rest','open','partial','oppose']:
            yield f'C_{key}_{pose}.png'
            yield f'L_{key}_{pose}.png'


def compact(work,out):
    rows=table(work/'summary.csv')
    with (out/'Results.csv').open('w',encoding='utf-8-sig',newline='') as f:
        wr=csv.writer(f,delimiter=';')
        wr.writerow(['Ресурс','Поза','Рука','Пары Blender','Julia majority','Julia strict','Julia folds',
                     'Кожа с хакама','Площадь ±50%, граней','Доля, %','Макс. растяжение перепонки, ×',
                     'Между метками, мм','Направление к указат., cos','Метки навстречу, cos'])
        for r in rows:
            if r['model']=='W' and (r['side']=='R' or r['pose'] not in ['rest','open','partial','oppose']):
                continue
            if r['model']=='A' and r['pose'].startswith('old'):
                continue
            name={'B':'3Б','W':'Проба весов','A':'4А'}[r['model']]
            pose={'bind':'Bind','oldRest':'Original покой','oldOpen':'Original раскрытие','oldOpp':'Original противопоставление',
                  'rest':'Покой','open':'Раскрытие','partial':'Сгиб','oppose':'Противопоставление'}[r['pose']]
            wr.writerow([name,pose,{'L':'Л','R':'П'}[r['side']]]+
                        [r[k] for k in ['self','majority','strict','folds','p03','area50']]+
                        [str(round(float(r[k]),3)).replace('.',',') for k in ['area50pct','webMax','pads_mm','aim','facing']])
    return rows


def archive(work,out,asset):
    files=[BASE.with_suffix(k) for k in ['.blend','.fbx']]+[Path('build/vs-release/tools/julia_detailed_2a.exe')]
    listed=[(f,str(f)) for f in files]+[(asset.with_suffix(ext),'Detailed_4A'+ext) for ext in ['.blend','.fbx']]
    listed+=[(f,'cyclesB\\'+f.name) for f in sorted((work/'cyclesB').glob('*.f32'))]
    sums=''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+n+'\n' for p,n in listed)
    (out/'resources.sha256').write_text(sums,encoding='ascii')
    with zipfile.ZipFile(out/'Measurements.zip','w',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as z:
        z.writestr('resources.sha256',sums)
        for p in sorted(SRC.iterdir()):
            if p.is_file() and p.suffix in ['.py','.ps1','.cpp','.hpp','.js','.html']:
                z.write(p,'tools/raphtalia/detailed_4a/'+p.name)
        doc=Path('docs/detailed_4a.md')
        if doc.exists():
            z.write(doc,doc.as_posix())
        for name in ['summary.csv','isolated.csv','angles.csv','centers.csv','bridges.csv']:
            z.write(work/name,name)
        for folder in ['B','W','third','final','clothingB','cyclesB','reach','samples','stock','original']:
            for p in sorted((work/folder).rglob('*')):
                if p.suffix in ('.csv','.txt') and (folder!='original' or p.suffix=='.txt'):
                    z.write(p,p.relative_to(work).as_posix())
        for name in ['verify','B','W','third','final','tests','cycles','Gsave','Gexport','Detailed_4A-export','fit','training','samples','reproduce']:
            p=work/(name+'.log')
            if p.is_file():
                raw=p.read_bytes()
                content=raw.decode('utf-16' if raw.startswith(b'\xff\xfe') else 'utf-8',errors='replace')
                z.writestr('logs/'+p.name,content.encode('utf8'))
        # Preserve a raw, unfitted record of the imported CPU streams.
        for folder in ['B','W','third','final']:
            for p in sorted((work/folder).glob('*.f32')):
                z.write(p,p.relative_to(work).as_posix())
            z.write(work/folder/'surface.npz',folder+'/surface.npz')
        z.write(work/'final/sweep.bin','final/sweep.bin')
        z.write(out/'Results.csv','Results.csv')
    with zipfile.ZipFile(out/'Measurements.zip') as z:
        assert z.testzip() is None
        print('Archive checked:',len(z.namelist()),'entries')


def build(work,out,asset):
    centers.measure(work)
    names=list(expected_images())
    for n in names:
        path=out/'Views'/n
        assert path.is_file() and path.stat().st_size>10000,n
        with path.open('rb') as f:
            assert f.read(8)==b'\x89PNG\r\n\x1a\n'
    print(len(names),'renders present')
    data=dict(summary=compact(work,out),angles=table(work/'angles.csv'),models=geometry(work))
    for key,folder in [('cloth','final'),('base','clothingB'),('tight','third')]:
        data[key]={r['pose']:r for r in table(work/folder/'blender.csv')}
    (out/'Motion.js').write_text('const DATA='+json.dumps(data,separators=(',',':'))+';\n',encoding='utf8')
    viewer=(SRC/'viewer.js').read_text(encoding='utf8')
    html=(SRC/'gallery.html').read_text(encoding='utf8').replace('/*VIEWER*/',viewer)
    (out/'Compare.html').write_text(html,encoding='utf8')
    archive(work,out,asset)


if __name__=='__main__':
    build(*map(Path,sys.argv[1:]))
