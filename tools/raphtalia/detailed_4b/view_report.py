"""Render selected FBX frames, then package a self-contained local inspection page."""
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
BLEND = HERE.parents[2]/'deliverables/Detailed-4A/Detailed_4A.blend'
BLENDER = r'C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe'


def table(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def selection(group, data, surface):
    if group == 'control':
        return {0:'Поза Original', 1:'Только углы 4А', 2:'Углы и оси 4А'}
    result = {}
    def add(i, caption):
        result[i] = result[i]+' · '+caption if i in result else caption
    def series(phase):
        return [i for i, r in enumerate(data) if r['phase'] == phase and int(r['cycle']) <= 1]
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
        add(max(range(len(data)), key=lambda i: float(surface[i]['thumbStretch'])),
            'Макс. растяжение')
        valid = [i for i,r in enumerate(data) if r['phase'] != 'Empty']
        add(min(valid, key=lambda i: float(surface[i]['minArea'])), 'Мин. площадь')
        add(min(valid, key=lambda i: float(data[i]['skin_mm'])), 'Мин. зазор Julia')
        add(min(valid, key=lambda i: float(surface[i]['skin_mm'])), 'Мин. зазор BVH')
    return result


def render(args, group, ids):
    script = HERE/'view_render.py'
    path = args.run/(group+'.bin')
    # Only reuse frames that have identical raw poses, model, inputs and renderer.
    key = hashlib.sha256()
    for source in (script, BLEND, args.audit/'skin.bin', args.audit/'bones.txt'):
        key.update(source.read_bytes())
    poses = np.memmap(path, mode='r', dtype='<f4').reshape(-1, 67*16+3)
    for i in ids:
        key.update(str(i).encode())
        key.update(poses[i].tobytes())
    mark = args.work/(group+'.sha256')
    if not mark.exists() or mark.read_text() != key.hexdigest():
        command = [args.blender, '-b', '--factory-startup', '-noaudio', '--disable-autoexec',
                   '--python-exit-code', '1', BLEND, '-P', script, '--', path, args.audit,
                   args.work, *map(str, ids)]
        subprocess.run(command, check=True, env=dict(os.environ, OPTIX_CACHE_PATH=str(args.work),
                       PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1'))
        mark.write_text(key.hexdigest(), encoding='ascii')
    return {int(r['frame']): r for r in table(args.work/(group+'.csv'))}


def trace(run):
    """One actual cycle at 120 Hz, including both changes of authority."""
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
    report['subframes'] = [int(r['to_tick']) for r in table(run/'display.csv') if r['row']=='mismatch']
    payload = json.dumps(report, separators=(',',':'), allow_nan=False).replace('</','<\\/')
    (output/'Compare.html').write_text(page.replace('/*MEASUREMENTS*/',payload), encoding='utf-8')


def package(args):
    args.work.mkdir(exist_ok=True, parents=True)
    images = args.output/'Views'
    images.mkdir(exist_ok=True, parents=True)
    report = dict(groups={}, error=0.)
    geometry = None
    def pack(a):
        return b64encode(a.tobytes()).decode('ascii')
    for group in ('frames','free','control'):
        source = args.run/(group+'.csv')
        if not source.is_file():
            continue
        data = table(source)
        surface = table(args.audit/(group+'_surface.csv'))
        assert len(data) == len(surface) == (args.run/(group+'.bin')).stat().st_size//4300
        ids = selection(group, data, surface)
        print(group, list(ids), flush=True)
        checks = render(args, group, ids)
        frames = []
        for i, caption in ids.items():
            assert int(surface[i]['frame']) == int(data[i].get('frame', i)) == i
            key = f'{group}_{i}'
            error = float(checks[i]['max_error_mm'])
            report['error'] = max(error, report['error'])
            world = [float(checks[i][axis+'_mm']) for axis in 'xyz']
            row = dict(data[i], label=caption, file=key, frame=i, error=error, world=world)
            row['bvh'] = float(surface[i]['skin_mm'])
            for field in ['thumbStretch','thumb50','minArea','selfLNew','hand02New','hand03New']:
                row[field] = float(surface[i][field])
            with np.load(args.work/(key+'.npz')) as mesh:
                if geometry is None:
                    geometry = mesh['tri']
                    report.update(tri=pack(geometry), vertices=len(mesh['points']))
                assert np.array_equal(geometry, mesh['tri'])
                assert abs(float(mesh['minimum'])-row['minArea']) < .001
                row.update(xyz=pack(mesh['points']), strain=pack(mesh['stretch']),
                           area=pack(mesh['area']), worst=int(mesh['worst']),
                           sphere=mesh['sphere'].round(5).tolist())
            for angle in ['thumb','edge','map_thumb','map_edge'] + (['wide'] if group == 'frames' else []):
                shutil.copyfile(args.work/(key+'_'+angle+'.webp'), images/(key+'_'+angle+'.webp'))
            frames.append(row)
        report['groups'][group] = frames
    assert report['groups']
    publish(args.run, args.output, report)
    print('Max error (mm)',report['error'],flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run','audit','work','output'):
        parser.add_argument(name, type=lambda p: Path(p).resolve())
    parser.add_argument('--blender', default=BLENDER)
    package(parser.parse_args())
