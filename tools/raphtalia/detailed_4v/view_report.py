"""Replay selected Julia 4V frames with the 4B cameras and package the comparison."""
import argparse
from base64 import b64encode
import csv
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess

import numpy as np

HERE = Path(__file__).resolve().parent
ASSETS = HERE.parents[2]/'deliverables'
BLEND = ASSETS/'Detailed-4A/Detailed_4A.blend'
BASE = ASSETS/'Detailed-4B'
BLENDER = r'C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe'


def table(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def selection(group, data, surface=None):
    """Match the 4B gallery by event, never by identical tick numbers."""
    result = {}
    def add(i, caption):
        result[i] = result[i]+' · '+caption if i in result else caption
    def series(phase, cycle=1):
        return [i for i, r in enumerate(data) if r['phase'] == phase and
                int(r['cycle']) == (0 if group == 'free' else cycle)]
    def nearest(ids, closure):
        return min(ids, key=lambda i: abs(float(data[i]['closure'])-closure))
    close, opening = series('Closing'), series('ReleaseOpening')
    if group == 'free':
        add(close[0], 'Раскрытие')
        add(nearest(close, .5), 'Половина хода')
        add(next(i for i in close if int(data[i]['support'])), 'Первая опора')
        add(nearest(close, 1.), 'Обхват')
        add(next(i for i in opening if not int(data[i]['release_support'])), 'Потеря опоры')
        add(opening[-1], 'Возврат')
    else:
        def moment(phase, fraction):
            ids = series(phase)
            return ids[round(fraction*(len(ids)-1))]
        add(moment('Align', .43), 'Подвод')
        add(moment('ReadyToGrasp', 0), 'Перед захватом')
        add(nearest(close, .58), 'Сгиб')
        add(moment('Holding', 0), 'Обхват')
        add(moment('Transport', .55), 'Перенос')
        add(next(i for i in opening if not int(data[i]['attached'])), 'Отпускание')
        add(moment('Retreat', .50), 'Отвод')
        add(series('Holding', 4)[0], 'Другая цель')
        valid = [i for i,r in enumerate(data) if r['phase'] != 'Empty']
        add(min(valid, key=lambda i: float(data[i]['skin_mm'])), 'Мин. зазор Julia')
        if surface:
            add(min(valid, key=lambda i: float(surface[i]['skin_mm'])), 'Мин. зазор BVH')
            add(max(valid, key=lambda i: float(surface[i]['thumbStretch'])), 'Макс. растяжение')
            add(min(valid, key=lambda i: float(surface[i]['minArea'])), 'Мин. площадь с кубом')
            held = [i for i in valid if data[i]['phase'] in ('Holding','Transport')]
            add(min(held, key=lambda i: float(surface[i]['minArea'])), 'Складка под средним')
    return result


def angles(group):
    return ['thumb','edge','map_thumb','map_edge'] + (['wide'] if group == 'frames' else [])


def secondary(file, ids):
    """Closest additional approach to an edge, corner, flank or dorsal surface."""
    result = {i:{} for i in ids}
    with file.open(encoding='utf-8-sig', newline='') as stream:
        for p in csv.DictReader(stream):
            i = int(p['frame'])
            if i not in ids or p['digit'] not in 'TIMRP' or float(p['gap_mm'])>1.15:
                continue
            if p['feature']=='face' and p['surface'] not in ('flank','back'):
                continue
            key = p['digit'],p['side'],p['surface']
            old = result[i].get(key)
            if not old or float(old['gap_mm'])>float(p['gap_mm']):
                result[i][key] = p
    return result


def render(args, group, ids):
    script = HERE/'cube_render.py'
    path = args.run/(group+'.bin')
    poses = np.memmap(path, mode='r', dtype='<f4').reshape(-1, 67*16+7)
    key = hashlib.sha256()
    for source in (script, HERE.parent/'detailed_4b/view_render.py',
                   BLEND, args.audit/'skin.bin', args.audit/'bones.txt'):
        key.update(source.read_bytes())
    pending = {}
    for i in ids:
        label = f'{group}_{i}'
        digest = key.copy()
        digest.update(poses[i].tobytes())
        mark = args.work/(label+'.sha256')
        if (not mark.exists() or mark.read_text() != digest.hexdigest() or
            not (args.work/(label+'.npz')).exists() or
            any(not (args.work/(label+'_'+a+'.webp')).exists() for a in angles(group))):
            pending[i] = mark, digest.hexdigest()
    if pending:
        command = [args.blender, '-b', '--factory-startup', '-noaudio', '--disable-autoexec',
                   '--python-exit-code', '1', BLEND, '-P', script, '--', path, args.audit,
                   args.work, *map(str, pending)]
        subprocess.run(command, check=True, env=dict(os.environ, OPTIX_CACHE_PATH=str(args.work),
                       PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1'))
        for mark, digest in pending.values():
            mark.write_text(digest, encoding='ascii')


def trace(run):
    """Use the first complete cycle for the time slider."""
    rows = [r for r in table(run/'frames.csv') if r['cycle']=='1' and r['phase'] in
            ('ReadyToGrasp','Closing','Holding','Transport','ReleaseOpening','Retreat')]
    rows = rows[:next(i for i,r in enumerate(rows) if r['phase']=='Retreat')+1]
    assert all(int(r['tick'])==int(rows[0]['tick'])+i for i,r in enumerate(rows))
    fields = ['tick','attached','support','release_support','reported','skin_mm',
              'index_mm','middle_mm','ring_mm','thumb_mm','closure']
    return [[r['phase']]+[round(float(r[k]),5) for k in fields] for r in rows]


def publish(run, output, report):
    page = (HERE/'view.html').read_text(encoding='utf-8')
    report['trace'] = trace(run)
    display = [r for r in table(run/'display.csv') if r.get('cycle','1')=='1']
    fields = ('phase','to_tick','alpha','attached','support','release_support','reported','skin_mm')
    report['display'] = dict(count=len(display),
                             gap=min(float(r['skin_mm']) for r in display),
                             diff=[{k:r[k] for k in fields} for r in display if int(r['mismatch'])])
    payload = json.dumps(report, separators=(',',':'), allow_nan=False).replace('</','<\\/')
    (output/'Compare.html').write_text(page.replace('/*MEASUREMENTS*/',payload), encoding='utf-8')


def negative(args, images, report):
    """Show the rejected BodyInstance pose with the same two skin-only cameras."""
    name = 'no_support'
    surface, = table(args.audit/(name+'_surface.csv'))
    pads = {p['digit']:p for p in table(args.audit/(name+'_surface_pads.csv'))}
    lines = (args.run/'refusals.txt').read_text(encoding='utf-8').splitlines()
    line = next(s for s in lines if s.startswith('closed without thumb:'))
    obs = dict(token.rstrip(':').split('=',1) for token in line.split() if '=' in token)
    assert 'Free owner=0' in line and float(obs['closure']) == 1
    assert not int(surface['support']) and all(int(pads[k]['engage']) for k in 'IMR')
    assert not int(pads['T']['engage'])
    render(args, name, [0])
    with np.load(args.work/'no_support_0.npz') as mesh:
        report['error'] = max(report['error'], float(mesh['error']))
        assert float(mesh['nearest']) >= float(surface['skin_mm'])-.002
    report['refused'] = dict(goal=obs['goal_mm'], angle=obs['goal_deg'],
                             thumb=pads['T']['gap_mm'], skin=surface['skin_mm'])
    for angle in angles(name):
        path = 'no_support_0_'+angle+'.webp'
        shutil.copyfile(args.work/path, images/path)


def package(args):
    args.work.mkdir(exist_ok=True, parents=True)
    if args.warm:
        data = table(args.run/(args.warm+'.csv'))
        render(args, args.warm, selection(args.warm, data))
        return
    images = args.output/'Views'
    images.mkdir(exist_ok=True, parents=True)
    reference = (BASE/'Compare.html').read_text(encoding='utf-8').split('const data=',1)[1]
    baseline = json.loads(reference.split(';\n',1)[0])['groups']
    report = dict(groups={}, error=0.)
    geometry = None
    def pack(a):
        return b64encode(a.tobytes()).decode('ascii')
    for group in ['frames','free']:
        data = table(args.run/(group+'.csv'))
        surface = table(args.audit/(group+'_surface.csv'))
        assert len(data) == len(surface) == (args.run/(group+'.bin')).stat().st_size//4316
        ids = selection(group, data, surface)
        print(group, list(ids), flush=True)
        pads = {i:{} for i in ids}
        for pad in table(args.audit/(group+'_surface_pads.csv')):
            i = int(pad['frame'])
            if i in ids:
                pads[i][pad['digit']] = pad
        extra = secondary(args.audit/(group+'_surface_near.csv'), ids)
        render(args, group, ids)
        frames = []
        for i, caption in ids.items():
            assert int(surface[i]['frame']) == int(data[i]['frame']) == i
            assert set(pads[i]) == set('TIMRP')
            key = f'{group}_{i}'
            row = dict(data[i], label=caption, file=key, frame=i, pads=pads[i])
            row['bvh'] = float(surface[i]['skin_mm'])
            row['extra'] = sorted(extra[i].values(), key=lambda x: float(x['gap_mm']))
            for field in ['thumbStretch','thumb50','minArea','thumbFace','areaFace','selfLNew','hand02New','hand03New']:
                row[field] = float(surface[i][field])
            with np.load(args.work/(key+'.npz')) as mesh:
                if geometry is None:
                    geometry = mesh['tri']
                    report.update(tri=pack(geometry), vertices=len(mesh['points']))
                assert np.array_equal(geometry, mesh['tri'])
                assert abs(float(mesh['minimum'])-row['minArea']) < .001
                assert float(mesh['nearest']) >= row['bvh']-.002
                report['error'] = max(report['error'], float(mesh['error']))
                row.update(xyz=pack(mesh['points']), strain=pack(mesh['stretch']),
                           area=pack(mesh['area']), worst=int(mesh['worst']),
                           center=mesh['center'].tolist(), axes=mesh['axes'].tolist(),
                           world=mesh['world'].tolist())
            reference = caption.split(' · ')[0]
            if reference == 'Другая цель':
                reference = 'Обхват'
            if reference in ('Мин. площадь с кубом','Складка под средним'):
                reference = 'Мин. площадь'
            match = next(r for r in baseline[group] if r['label']==reference)
            row['base'] = {k:match[k] for k in ['label','file','frame','bvh','minArea','thumbStretch']}
            for angle in angles(group):
                name = key+'_'+angle+'.webp'
                shutil.copyfile(args.work/name, images/name)
            for angle in ['thumb','edge']:
                name = match['file']+'_'+angle+'.webp'
                shutil.copyfile(BASE/'Views'/name, images/('4b_'+name))
            frames.append(row)
        report['groups'][group] = frames
    negative(args, images, report)
    publish(args.run, args.output, report)
    print('Max error (mm)',report['error'],flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run','audit','work','output'):
        parser.add_argument(name, type=lambda p: Path(p).resolve())
    parser.add_argument('--blender', default=BLENDER)
    parser.add_argument('--warm', choices=['frames','free'], help='Cache Cycles views before the BVH pass ends')
    package(parser.parse_args())
