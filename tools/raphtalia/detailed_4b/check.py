"""Check the FBX replays before publishing compact CSV files. No model data in the archive."""
import csv
import hashlib
from pathlib import Path
import shutil
import sys
import zipfile


def read(path):
    with path.open(encoding='utf-8-sig', newline='') as src:
        return list(csv.DictReader(src))


def empty_hand(path, archived):
    hashes = dict(line.split('  ', 1)[::-1] for line in archived.read('resources.sha256').decode().splitlines())
    cycles = list((path/'cyclesB').glob('*.f32'))
    assert len(cycles) == 6
    for p in cycles:
        assert hashlib.sha256(p.read_bytes()).hexdigest() == hashes['cyclesB\\'+p.name]
    files = [p for p in (path/'final').rglob('*') if p.is_file()]
    assert len(files) == 584
    assert len(list((path/'final/controls').glob('*.txt'))) == 75
    assert len(read(path/'final/reach/reach.csv')) == 76
    assert (path/'final/sweep.bin').stat().st_size == 605*5930*12
    for p in files:
        assert p.read_bytes() == archived.read(p.relative_to(path).as_posix()), p
    print('4A unchanged:', len(files), 'files, 75 controls, 76 Reach, 605 samples')


def check(run, name):
    audit = run/'audit'
    surface = read(audit/(name+'_surface.csv'))
    assert len(surface) == (run/(name+'.bin')).stat().st_size//4300
    for r in surface:
        assert not any(int(v) for k,v in r.items() if k.endswith('New')), (name,r)
        assert not any(int(r[k]) for k in ('selfL','digitL','hand02','hand03','p03','p23')), (name,r)
        if r['skin_mm']:
            assert float(r['skin_mm']) > .2 and min(float(r[k]) for k in ('kimono_mm','hakama_mm')) > 0, (name,r)
    active = [r for r in surface if r['skin_mm']]
    print(name, len(surface), 'frames, min surface gap', min(float(r['skin_mm']) for r in active),
          'mm, max thumb stretch', max(float(r['thumbStretch']) for r in surface))
    if name == 'display':
        assert len(active)==sum(int(r['samples']) for r in read(run/'display.csv') if r['row']=='phase')
        return []
    data = read(run/(name+'.csv'))
    assert len(data)==len(surface)
    pads = read(audit/(name+'_surface_pads.csv'))
    assert len(pads)==len(active)*5
    for p in pads:
        f=data[int(p['frame'])]
        if (f['phase'] in ('Holding','Transport') or (name=='free' and float(f['closure'])==1)) and p['digit']!='P':
            assert float(p['inside_mm'])>0 and float(p['normalToBall'])>0 and float(p['facing'])>=.65, p
            assert 0<=float(p['gapBeyond5_mm'])<=1.15, p
    phases=[]
    for cycle,phase in dict.fromkeys((r['cycle'],r['phase']) for r in data):
        group=[r for r in data if r['cycle']==cycle and r['phase']==phase]
        surfaces=[surface[int(r['frame'])] for r in group]
        def minimum(rows,key):
            return min((float(r[key]) for r in rows if r[key]),default='')
        mismatches=sum(r['reported']!='-1' and r['reported']!=r['release_support' if phase=='ReleaseOpening' else 'support'] for r in group)
        assert not mismatches
        phases.append(dict(cycle=cycle,phase=phase,first=group[0]['tick'],last=group[-1]['tick'],
            ticks=len(group),attached=sum(int(r['attached']) for r in group),
            engage=sum(int(r['support']) for r in group),release=sum(int(r['release_support']) for r in group),
            reported=sum(r['reported']!='-1' for r in group),mismatch=mismatches,
            hand_mm=minimum(group,'skin_mm') if phase!='Empty' else '',
            skin_mm=minimum(surfaces,'skin_mm'),kimono_mm=minimum(surfaces,'kimono_mm'),
            hakama_mm=minimum(surfaces,'hakama_mm'),maxStretch=max(float(r['thumbStretch']) for r in surfaces),
            minArea=minimum(surfaces,'minArea'),maxStep_mm=max(float(r['step_mm']) for r in surfaces)))
    return phases


def main(work):
    run=work/'run'
    if (work/'check4a').exists():
        with zipfile.ZipFile('deliverables/Detailed-4A/Measurements.zip') as archived:
            empty_hand(work/'check4a',archived)
    rows=check(run,'free')+check(run,'frames')
    check(run,'display')
    report=work/'report'
    report.mkdir(exist_ok=True)
    with (report/'Results.csv').open('w',newline='',encoding='utf-8') as out:
        writer=csv.DictWriter(out,rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    for name in ['cycle.csv','control.csv','refusals.txt']:
        shutil.copyfile(run/name,report/name)
    with zipfile.ZipFile(report/'Measurements.zip','w',compression=zipfile.ZIP_DEFLATED,compresslevel=9) as archive:
        for p in sorted(run.rglob('*.csv')):
            archive.write(p,p.relative_to(run))
        archive.write(work/'grip.log','grip.log')
        for p in [report/'Results.csv',run/'refusals.txt']:
            archive.write(p,p.name)


if __name__=='__main__':
    main(Path(sys.argv[1]))

