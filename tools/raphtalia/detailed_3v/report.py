"""Validate the joint trial and package the measurement tables, without scene copies."""
import csv
import json
import shutil
import sys
from collections import Counter
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
import numpy as np
from inputs import check,digest
from frames import primary,verify
from refine import extra
from variant import validate
from render import BENDS,STEPS,NEAR,TRIAL,FOLDS

HERE=Path(__file__).resolve().parent
SERIES=('calmL','calmR','armL','armR','relaxR','wristR','shortL','shortR')


def read(path):
    with path.open(newline='', encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def save(path,rows):
    with path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def audit(work):
    check(work)
    for mode in ['cycles','holdout']:
        verify(work,mode)
    validate(work)
    outcomes=read(work/'reachB/reach.csv')
    assert all(r['ok']=='1' for r in outcomes)
    assert Counter(r['state'] for r in outcomes)=={'succeeded':72,'cancelled':2,'failed':2}
    assert all(r['reason']=='outside geometric shell' for r in outcomes if r['state']=='failed')
    for tag in 'AB':
        assert digest(work/f'cloth{tag}.csv')==digest(work/f'prior/cloth{tag}.csv')
    with ZipFile('deliverables/Detailed-3B/Measurements.zip') as z:
        for tag in 'BT':
            for key in ['reach','spots','gap']:
                assert (work/f'{key}reach{tag}.csv').read_bytes()==z.read(f'arms/{key}B.csv')
            hits=read(work/f'reachreach{tag}.csv')
            assert len(hits)==1890 and all(r['p03']==r['p23']=='0' for r in hits)
            assert [sum(int(r[k]) for r in hits) for k in ('required','expanded','dense')]==[74,340,1762]
    states=read(work/'cyclesB/ticks.csv')+read(work/'holdoutB/ticks.csv')
    save(work/'kinematics.csv',states)
    peaks=[]
    for s in SERIES:
        group=[r for r in states if r['series']==s]
        row=dict(series=s,states=len(group))
        for key in ('fixed_mm','fixed_deg','moving_mm','moving_deg','landed_d_mm','landed_d_deg','leg_v','leg_a','upper_v','upper_a','root_v','root_a'):
            row[key]=max(float(r[key] or 0) for r in group)
        for key in ('margin_deg','fixed_min','fixed_skin','moving_min','moving_skin'):
            row[key]=min(float(r[key]) for r in group)
        row['surface_abs_mm']=max(abs(float(r[foot+'_'+k])) for r in group for foot in ('fixed','moving')
                                  if foot=='fixed' or float(r['lift_mm'])==0 for k in ('min','max','skin'))
        assert row['surface_abs_mm']<=.5
        for k in ('moving_mm','moving_deg','moving_x','moving_y','moving_z','moving_skin'):
            row['land_'+k]=group[672][k]
        for k in ('return_q_deg','return_nodes_mm'):
            row[k]=group[-1][k]
        peaks.append(row)
    save(work/'maxima.csv',peaks)
    data={}
    summary=[]
    for tag in 'ABT':
        contacts=read(work/f'bends{tag}.csv')
        assert len(contacts)==38 and all(r['p43']==r['confirmed'] for r in contacts)
        assert all(r['first4']==r['roi4']==r['miss']=='0' for r in read(work/f'rays{tag}.csv'))
        assert len(read(work/f'thigh{tag}.csv'))==24
        data[tag]={('bends',r['pose']):r for r in contacts}
        for r in read(work/f'base_control_{tag}.csv'):
            for g in ('samples','motion','reach'):
                data[tag][g,r['t']]=r
        rows=[]
        for s in SERIES:
            a=read(work/f'base_{s}_{tag}.csv')
            assert [int(r['t']) for r in a]==primary(s)
            if s!='shortL':
                b=read(work/f'extra_{s}_{tag}.csv')
                assert [int(r['t']) for r in b]==extra(s)
                a+=b
            a.sort(key=lambda r:int(r['t']))
            assert len({r['t'] for r in a})==len(a)
            assert all(int(r['p43'])==0 for r in a)
            if s not in ('relaxR','wristR'):
                assert all(int(r['p03'])==int(r['p23'])==0 for r in a)
            for r in a:
                data[tag]['holdout' if s.startswith('short') else 'cycles',s+'_'+r['t']]=r
                if tag!='A':
                    other=data['A']['holdout' if s.startswith('short') else 'cycles',s+'_'+r['t']]
                    assert r['p23']==other['p23']
                    if tag=='B':
                        assert r['p03']==other['p03']
                assert abs(float(r['rear_pelvis'])-float(r['rear_world'])+
                           float(states[SERIES.index(s)*1993+int(r['t'])]['ry_mm']))<.001
            row=dict(series=s,model=tag,count=len(a))
            for k in ('p03','p23','p43','p33','p33rear','plane33_mm','p03R_mm','expand','shrink',
                      'a50_center','a50_rear','rear_world','rear_pelvis','rim_world','rim_pelvis',
                      'p22','hair','thighL','thighR','sleeveL','sleeveR','gapR_edges'):
                values=[(float(r[k]),int(r['t'])) for r in a if r[k]!='']
                if k.startswith(('thigh','sleeve','gap')):
                    pick=min(values,default=('',''))
                else:
                    pick=max(values,key=lambda v:v[0],default=('',''))
                row[k],row[k+'_tick']=pick
            summary.append(row)
            rows+=a
        assert len(rows)==1960
        save(work/f'mesh{tag}.csv',rows)
    save(work/'extrema.csv',summary)
    print('Verified 3 x 15944 states and 3 x 1960 garment observations')
    return data

GROUPS={
    'Левая нога':'upL moveL downL loadL backL finish start',
    'Правая нога':'upR moveR downR loadR backR',
    'Складки':'front rear rearR foldR foldRv testR testRear shift',
    'Руки и лента':'replayL replayR sleeve gap hair',
    'Пальцы':'under peak reverse twist twist2 wrist finger bent relaxPeak fstep',
    'Контакты бедра':'L34 L34detail L7 L7detail R4 R4detail R6 Rback L36'
}

def gallery(work,dest,data):
    from PIL import Image
    frames={v[0]:v for v in BENDS+STEPS+NEAR+FOLDS}
    trial={v[0] for v in TRIAL}
    gallery=[]
    checks=[]
    for category,keys in GROUPS.items():
        for key in keys.split():
            _,name,path,angle,size,*center=frames[key]
            slide=dict(key=key,group=category,title=name,az=angle,span=size,models={})
            group,pose=path.split('/')
            for tag in ('ABT' if key in trial else 'AB'):
                src=work/f'images/{tag}/{key}.png'
                with Image.open(src) as img:
                    assert img.size==(896,896)
                    mask=np.array(img.getchannel('A'))>=128
                if tag!='A':
                    checks.append(dict(view=key,left=previous,right=tag,azimuth=angle,scale_m=size,
                                       silhouette_iou=round((base&mask).sum()/(base|mask).sum(),6)))
                base,previous=mask,tag
                target=dest/'Views'/tag/src.name
                target.parent.mkdir(parents=True,exist_ok=True)
                shutil.copyfile(src,target)
                row=data[tag][group,pose]
                slide['models'][tag]={k:row[k] for k in ('p03','p23','p33','p43','p03R_mm','rear_world',
                    'rear_pelvis','a50_center','gapR_edges','expand','shrink','hair','cross_median_z') if row.get(k,'')!=''}
            gallery.append(slide)
    assert len(gallery)==len(frames)==44
    save(work/'silhouette.csv',checks)
    template=(HERE/'gallery.html').read_text(encoding='utf8')
    (dest/'Compare.html').write_text(template.replace('/*DATA*/',json.dumps(gallery,ensure_ascii=False)),encoding='utf8')


def pack(work,dest):
    resources=[Path(f'deliverables/Detailed-3{t}/Detailed_3{t}.{ext}') for t in 'AB' for ext in ('blend','fbx')]
    resources += [Path('build/vs-release/tools/julia_detailed_2a.exe'), Path('deliverables/Detailed-3B/Measurements.zip')]
    resources += [work/'patch.blend',work/'patch.fbx',work/'reachB/globals.f32']
    for mode in ('cycles','holdout'):
        resources+=sorted((work/(mode+'B')).glob('*.f32'))
    names=['kinematics.csv','maxima.csv','extrema.csv','cyclesB/reach.csv','extra.csv','export.log','foldsA.csv','foldsB.csv',
           'reachreachB.csv','gapreachB.csv','spotsreachB.csv','samplesB.log','samplesT.log','cyclesB.log','holdoutB.log']
    if (dest/'Compare.html').exists():
        names.append('silhouette.csv')
    for tag in 'ABT':
        names+=[f'{k}{tag}.csv' for k in ('base_control_','thigh','bends','rays','mesh','cloth')]
    archive=dest/'Measurements.zip'
    with ZipFile(archive,'x',compression=ZIP_DEFLATED,compresslevel=8) as z:
        for f in names:
            z.write(work/f,f)
        for p in sorted(HERE.iterdir()):
            if p.is_file() and p.suffix in ('.py','.cpp','.hpp','.ps1','.html'):
                z.write(p,'tools/raphtalia/detailed_3v/'+p.name)
                resources.append(p)
        z.writestr('resources.sha256',''.join(digest(p)+'  '+(str(p.relative_to(work)) if p.is_relative_to(work)
                   else str(p.resolve().relative_to(HERE.parents[2])))+'\n' for p in resources))
        z.writestr('README.txt',(HERE/'measurements.txt').read_bytes())
    with ZipFile(archive) as z:
        assert z.testzip() is None


if __name__=='__main__':
    work,dest=[Path(a).resolve() for a in sys.argv[1:3]]
    data=audit(work)
    dest.mkdir(parents=True,exist_ok=False)
    if (work/'images').is_dir():
        gallery(work,dest,data)
    pack(work,dest)
