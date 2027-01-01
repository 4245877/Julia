"""Cross-check BodyInstance, independently skinned FBX triangles and displayed poses."""
import csv
from pathlib import Path
import shutil
import sys
import zipfile


def read(path):
    with path.open(encoding='utf-8-sig', newline='') as src:
        yield from csv.DictReader(src)


def write(path, rows):
    with path.open('w', encoding='utf-8', newline='') as dst:
        writer = csv.DictWriter(dst, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def require(ok, *where):
    if not ok:
        raise ValueError(where)


def check(run, name):
    audit = run/'audit'
    surfaces = list(read(audit/(name+'_surface.csv')))
    require(surfaces and len(surfaces)*4316 == (run/(name+'.bin')).stat().st_size, name)
    for s in surfaces:
        require(s['scope'] == 'all' and not any(int(v) for k,v in s.items() if k.endswith('New')), name, s)
        require(not any(int(s[k]) for k in ('selfL','digitL','hand02','hand03','p03','p23')), name, s)
        if s['skin_mm']:
            require(float(s['skin_mm']) > .2 and min(float(s[k]) for k in ('kimono_mm','hakama_mm')) > 0, name, s)
    active = [s for s in surfaces if s['skin_mm']]
    pads = list(read(audit/(name+'_surface_pads.csv')))
    require(len(pads)==5*len(active), name, 'pad count')
    if name=='no_support':
        require(len(active)==1 and active[0]['support']=='0' and active[0]['release_support']=='0', name)
        require({p['digit'] for p in pads if p['engage']=='1'}==set('IMR'), name, pads)
        print('Full closure without opposition verified by the independent surface')
        return []

    data = list(read(run/(name+'.csv')))
    require(len(data)==len(surfaces), name, 'row count')
    display = name=='display'
    mismatch = reports = 0
    maximum = 0.
    for index,(r,s) in enumerate(zip(data,surfaces)):
        require(int(s['frame'])==int(r['frame'])==index and bool(s['skin_mm'])==(r['phase']!='Empty'), name, r)
        if not s['skin_mm']:
            continue
        # Check BOTH thresholds, even away from transitions and before the controller publishes a contact.
        require(r['support']==s['support'] and r['release_support']==s['release_support'], name, r, s)
        support = s['release_support' if r['phase']=='ReleaseOpening' else 'support']
        observed = r['reported']!='-1'
        reports += observed
        wrong = observed and r['reported']!=support
        if observed:
            maximum=max(maximum,abs(float(r['skin_mm'])-float(s['skin_mm'])))
        require(r['attached']=='0' or (support=='1' and observed), name, r)
        if display:
            require(bool(int(r['mismatch']))==wrong, r)
            require(not wrong or (r['attached']=='0' and r['phase'] in ('Closing','ReleaseOpening')), r)
        else:
            require(not wrong, name, r, s)
        mismatch += wrong
    require(maximum<.001, name, 'contact gap discrepancy in mm', maximum)
    digits = dict(zip('TIMRP', ('thumb','index','middle','ring','little')))
    for p in pads:
        r=data[int(p['frame'])]
        if p['release']=='1':
            require(p['surface']=='pad' and float(p['along_mm'])>=5 and float(p['inside_mm'])>0, name, p)
        if not display:
            digit=digits[p['digit']]
            require(abs(float(r[digit+'_mm'])-float(p['gap_mm']))<.001, name, r, p)
            require(r[digit+'_active']==p['engage'], name, r, p)
        if r['phase'] in ('Holding','Transport') or (name=='free' and float(r['closure'])==1):
            require((p['engage']=='1')==(p['digit']!='P'), r, p)
            if p['digit']!='P':
                require(p['surface']=='pad' and p['side']==('-Y' if p['digit']=='T' else '+Y') and
                        float(p['inside_mm'])>0 and float(p['along_mm'])>=5 and float(p['gapBeyond5_mm'])<=1.15, r,p)
    print(name, len(data), 'poses,',len(active),'with cube,',reports,'reported,',mismatch,'metadata differences,',
          'min skin mm',min(float(s['skin_mm']) for s in active),'max observed delta mm',round(maximum,7))
    if display:
        return []
    phases=[]
    for cycle,phase in dict.fromkeys((r['cycle'],r['phase']) for r in data):
        group=[r for r in data if r['cycle']==cycle and r['phase']==phase]
        part=[surfaces[int(r['frame'])] for r in group]
        def low(rows,key):
            return min((float(r[key]) for r in rows if r[key]),default='')
        phases.append(dict(cycle=cycle,phase=phase,first=group[0]['tick'],last=group[-1]['tick'],
            ticks=len(group),attached=sum(int(r['attached']) for r in group),
            engage=sum(int(r['support']) for r in group),release=sum(int(r['release_support']) for r in group),
            reported=sum(r['reported']!='-1' for r in group),mismatch=mismatch,
            hand_mm=low(group,'skin_mm') if phase!='Empty' else '',
            skin_mm=low(part,'skin_mm'),kimono_mm=low(part,'kimono_mm'),hakama_mm=low(part,'hakama_mm'),
            maxStretch=max(float(r['thumbStretch']) for r in part),minArea=low(part,'minArea'),
            maxStep_mm=max(float(r['step_mm']) for r in part)))
    return phases


def main(work):
    run=work/'run'
    rows=check(run,'free')+check(run,'frames')
    check(run,'display')
    check(run,'no_support')
    cycles=list(read(run/'cycle.csv'))
    require([c['cycle'] for c in cycles]==list('1234'), 'cycle count')
    display=list(read(run/'display.csv'))
    for c in cycles:
        samples=[r for r in display if r['cycle']==c['cycle']]
        require(len(samples)==3*int(c['object_ticks']), 'missing display poses', c)
        require(all(float(r['alpha'])==(.25,.50,.75)[i%3] for i,r in enumerate(samples)), 'display fractions')
        print('Cycle',c['cycle'],'display',len(samples),'metadata differences',sum(int(r['mismatch']) for r in samples))
    require(len(list(read(run/'world.csv')))==sum(int(c['object_ticks']) for c in cycles), 'world pose count')
    # Report incidental proximity separately from the selected support on each distal pad.
    closest={}
    for p in read(run/'audit/frames_surface_near.csv'):
        key=tuple(p[k] for k in ('digit','surface','feature','side'))
        if key not in closest or float(p['gap_mm'])<float(closest[key]['gap_mm']):
            closest[key]=p
    write(run/'nearest.csv',list(closest.values()))
    report=work/'report'
    report.mkdir(exist_ok=True)
    write(report/'Results.csv',rows)
    for name in ('cycle.csv','refusals.txt'):
        shutil.copyfile(run/name,report/name)
    with zipfile.ZipFile(report/'Measurements.zip','w',compression=zipfile.ZIP_DEFLATED) as archive:
        for p in sorted(run.rglob('*.csv')):
            archive.write(p,p.relative_to(run))
        for p in (work/'grip.log',report/'Results.csv',run/'refusals.txt'):
            archive.write(p,p.name)


if __name__=='__main__':
    main(Path(sys.argv[1]))
