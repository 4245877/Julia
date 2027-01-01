"""Cross-check the exported pair against Julia and 3A, then save compact evidence."""
from collections import Counter
import csv
from pathlib import Path
import re
import sys
from zipfile import ZipFile, ZIP_DEFLATED
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'detailed_3a'))
from verify import log, read, sha, signature


def matching(a, b, glob, count):
    expected = {f.name:sha(f) for f in a.glob(glob)}
    assert len(expected)==count and {f.name:sha(f) for f in b.glob(glob)}==expected
    print('Identical files',glob,count,a.name,b.name)


def table(file):
    return {r['pose']:r for r in read(file)}


def payload(work, dest):
    base, static = signature(work/'Detailed_3A.fbx')
    check, final = signature(dest/'Detailed_3B.fbx')
    assert base==check and len(base['images'])==13 and static.keys()==final.keys()
    groups = np.load(work/'original.npz')['names'][[21,22,23,24,48,49,50]]
    assert {k for k in static if static[k]!=final[k]}=={(('Raphtalia.Body',n),'weights') for n in groups}
    print('FBX identical geometry, normals, 13 images, eyelids, bind, UV, material assignments')
    print('Only weight records changed:',*groups)
    with ZipFile('build/maintenance-audit/detailed-3a.zip') as z:
        for line in z.read('resources.sha256').decode().splitlines():
            sig,name=line.split('  ')
            if 'Detailed_3A.' in name:
                assert sha(Path(name)) == sig == sha(work/Path(name).name)
        for name in ('reach.csv','motion.csv'):
            for run in ('baseline/reach','final/reach','motionA','motionB','arms/A','arms/B'):
                assert (work/run/name).read_bytes()==z.read(name)
        assert sha(work/'arms/A/globals.f32')==sha(work/'arms/B/globals.f32')==z.read('fk.sha256').decode().split()[0]
        assert (work/'arms/B/globals.f32').stat().st_size==12164*73*16*4
    cases = read(work/'final/reach/reach.csv')
    assert all(r['ok']=='1' for r in cases)
    assert Counter(r['state'] for r in cases)=={'succeeded':72,'failed':2,'cancelled':2}
    assert all(r['reason']=='outside geometric shell' for r in cases if r['state']=='failed')
    print('Reach 76/76 and FK 12164 x 73 identical',sha(work/'arms/B/globals.f32'))
    matching(work/'arms/A',work/'arms/B','*.txt',1890)
    matching(work/'baseline/samples',work/'final/samples','*.txt',75)
    matching(work/'motionA',work/'motionB','*.txt',250)
    matching(work/'motionA',work/'motionB','*.csv',3)
    index = read(work/'motionA/index.csv')
    assert len(index)==250 and sum(int(r['holdout']) for r in index)==63
    for row in index:
        top = row['upper']
        if row['series']=='mix' and row['lower']=='bind':
            folder = 'arms/A' if top.startswith('r') and top!='relaxed' else 'baseline/samples'
            assert (work/folder/(top+'.txt')).read_bytes()==(work/'motionA'/(row['name']+'.txt')).read_bytes()
    for series in ('legL','legR','step','stepR'):
        for frame, sample in [('00','bind'),('10',series),('20','bind')]:
            assert (work/'motionB'/f'{series}_{frame}.txt').read_bytes()==(work/'final/samples'/(sample+'.txt')).read_bytes()
    print('Foot drift, sampled maxima (mm, deg)',*[max(float(r[k]) for r in index) for k in ('drift_mm','drift_deg')])
    with (work/'cpu.csv').open('w',newline='') as fp:
        writer = csv.writer(fp)
        writer.writerow(['pose','A50_3A','A50_3B'])
        counts = []
        for tag,filename in [('A','base.log'),('B','final.log')]:
            cpu = log(work/filename)
            assert len(cpu)==75
            other = (work/('motion'+tag+'.log')).read_bytes()
            other = other.decode('utf-16' if other.startswith(b'\xff\xfe') else 'utf-8-sig')
            print(other.strip().splitlines()[-1])
            cpu.update(dict(re.findall(r'(\w+) area50=(\d+)',other)))
            assert len(cpu)==325
            counts.append(cpu)
        for n in counts[0]:
            writer.writerow([n,counts[0][n],counts[1][n]])


def measurements(work):
    for prefix in ('reach','spots','gap'):
        assert (work/f'arms/{prefix}A.csv').read_bytes()==(work/f'arms/{prefix}B.csv').read_bytes()
    series = read(work/'arms/reachB.csv')
    for group,count in [('required',74),('expanded',340),('dense',1762)]:
        subset = [r for r in series if int(r[group])]
        assert len(subset)==count and all(r['p03']==r['p23']=='0' for r in subset)
        print(group,count,'p03=p23=0')
    a,b = [table(work/f'cloth{tag}.csv') for tag in 'AB']
    assert len(a)==325 and a.keys()==b.keys()==table(work/'cpu.csv').keys()
    with ZipFile('build/maintenance-audit/detailed-3a.zip') as z:
        archived = {r['pose']:r for r in csv.DictReader(z.read('C.csv').decode().splitlines())}
    evaluated = table(work/'evaluatedA.csv')
    assert len(evaluated)==len(table(work/'evaluatedB.csv'))==75
    for name,row in evaluated.items():
        assert all(a[name][k]==archived[name][k] for k in ('p03','p23','p33','p43'))
        assert all(row[k]==archived[name][k+'H'] for k in ('expand','shrink'))
    print('Matched all 75 3A BVH and area checks against C.csv')
    for n,ref in zip(('bind','legL','legR','step','stepR'),[(31,0,0),(77,2212,517),(47,3090,137),(39,630,111),(42,1022,13)]):
        assert tuple(int(a[n][k]) for k in ('p33','expand','shrink'))==ref
        print(n,'p33, stretch, shrink, rear mm',[[t[n][k] for k in ('p33','expand','shrink','rear_mm')] for t in (a,b)])
    for n,p03,left in [('relaxed',445,231),('mix_relaxed_legR',499,231),('mix_relaxed_stepR',468,231),('wrist',188,0)]:
        assert int(a[n]['p03'])==p03 and int(a[n]['p03L'])==left
    assert a['relaxed']['p23']==a['relaxed']['p23L']=='264'
    assert sum(n.startswith('mix_r') and 'relaxed' not in n and a[n]['p03']==a[n]['p23']=='0' for n in a)==30
    for n in a:
        assert a[n]['p43']==b[n]['p43']=='0'
        assert all(a[n][k]==b[n][k] for k in ('p23','p23L','p03','p03L','p31')),n
    x,y = [table(work/f'zones{tag}.csv') for tag in 'AB']
    assert len(x)==20 and x.keys()==y.keys() and all(x[n]['belt_sha']==y[n]['belt_sha'] for n in x)
    print('Upper guard in pelvis space unchanged in 20 captures')


def bundle(work,dest):
    selected = ['cpu.csv','surfaces.txt','base.log','final.log','build.log','export.log',
                'motionA/index.csv','final/reach/reach.csv','final/reach/motion.csv',
                'arms/dense.txt','arms/ticks.txt','arms/union.txt','arms/index.csv']
    for tag in 'AB':
        selected.extend([f'{k}{tag}.csv' for k in ('cloth','zones','pairs','evaluated','arms/spots','arms/reach','arms/gap')])
        selected.append('motion'+tag+'.log')
    for variant in ('smooth','hip','hard'):
        selected.append(f'cloth{variant}.csv')
    if (work/'gallery/silhouette.csv').exists():
        selected.append('gallery/silhouette.csv')
    resources = [work/'Detailed_3A.blend',work/'Detailed_3A.fbx',dest/'Detailed_3B.blend',dest/'Detailed_3B.fbx',
                 Path('build/vs-release/tools/julia_detailed_2a.exe'),work/'arms/A/globals.f32',work/'arms/B/globals.f32']
    resources += sorted(HERE.glob('*.py'))+sorted(HERE.glob('*.ps1'))+[HERE/'motion.cpp',HERE/'gallery.html']
    with ZipFile(dest/'Measurements.zip','x',compression=ZIP_DEFLATED) as archive:
        for p in resources:
            if p.parent==HERE:
                archive.write(p,'tools/raphtalia/detailed_3b/'+p.name)
        for name in selected:
            archive.write(work/name,name)
        archive.writestr('resources.sha256',''.join(sha(p)+'  '+str(p.relative_to(work) if p.is_relative_to(work) else p.name)+'\n' for p in resources))
    with ZipFile(dest/'Measurements.zip') as archive:
        assert archive.testzip() is None


if __name__=='__main__':
    work,dest = map(lambda v:Path(v).resolve(),sys.argv[1:3])
    payload(work,dest)
    if '--cpu' not in sys.argv:
        measurements(work)
        bundle(work,dest)
