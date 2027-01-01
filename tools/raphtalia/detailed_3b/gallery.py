"""Paired Cycles views. Render both versions against the same Julia matrices after FK checks."""
import csv
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/'detailed_2b'))
import review

HEIGHT = 896


def lower(pose, caption, direction):
    for label, suffix, az in [('профиль', 'Side', 84*direction),
                              ('спереди', 'Front', 0), ('сзади', 'Back', 180)]:
        yield (pose+suffix, caption+' · '+label, pose, az, 1.1, 0, -.035, .507)


CONTROLS = [
    ('shiftL', 'Таз влево', 'shiftL', 0, 1.27, 0, 0, .596),
    ('shiftR', 'Таз вправо', 'shiftR', 0, 1.27, 0, 0, .596),
    ('relaxed', 'Relaxed · правые пальцы', 'relaxed', -40, .47, -.185, -.05, .883),
    ('wrist', 'Запястья · правая кисть', 'wrist', -40, .47, -.185, -.05, .883),
    ('holeR', 'Правая пройма · вперёд 75°', 'forward75', -98, .59, -.115, -.02, 1.225),
    ('holeL', 'Левая пройма · в стороны 78°', 'lateral', 0, .59, .115, -.02, 1.225),
    ('idle', 'Idle · такт 400', 'idle', 0, 1.78),
    ('ready', 'Ready · такт 800', 'ready', 0, 1.78),
    ('resumed', 'Idle · такт 1 200', 'resumed', 0, 1.78),
]
REACH = [
    ('ranked', 'Правый рукав · 66/164', 'r66_164', -136, .93, -.12, 0, 1.),
    ('gap', 'Зазор · 66/164', 'r66_164', -9, .24, -.110436, -.00126, 1.03655),
    ('hair', 'Прядь и лента · 75/151', 'r75_151', -92, .93, -.18, 0, 1.),
]
BASE = [*lower('legR', 'Правое колено', -1), *lower('legL', 'Левое колено', 1),
        *lower('stepR', 'Правый шаг', -1), *lower('step', 'Левый шаг', 1),
        *lower('bind', 'Привязка', -1), *CONTROLS]
MOTION = [
    ('shiftRear', 'Таз влево · сзади', 'shift_12', 180, .88, 0, 0, .59),
    ('returnL', 'Рукав · возврат 12', 'relax_12', 41, .61, .182, -.05, .883),
    ('returnR', 'Кисть · возврат 11', 'hand_11', -40, .47, -.185, -.05, .883),
    ('both', 'Рука слева · 29/95 и шаг', 'arm29_10', 38, 1.62, .05, 0, .77),
    ('fingers', 'Relaxed · со сгибом', 'mix_relaxed_legR', -40, .47, -.185, -.05, .883),
    ('contactL', 'Relaxed · левый рукав', 'mix_relaxed_bind', 41, .61, .182, -.05, .883),
    ('armstep', 'Рука справа · 66/164 и шаг', 'mix_r66_164_stepR', -136, 1.5, -.025, 0, .72),
]
for key, caption, pose, angle, *camera in BASE:
    if pose not in ('legR', 'legL', 'stepR', 'step'):
        continue
    if key.endswith('Side'):
        for t in (9, 11):
            name = 'до пика' if t == 9 else 'возврат'
            MOTION.append((key+str(t), f'{caption} · {name}', f'{pose}_{t:02d}', angle, *camera))
    if key.endswith('Back'):
        for t in ([11, 15] if pose.startswith('step') else [11]):
            MOTION.append((key+str(t), f'{caption} · возврат {t}', f'{pose}_{t:02d}', angle, *camera))
VIEWS = BASE + MOTION + REACH


def render(work, tag, subset):
    import bpy
    for key in bpy.data.shape_keys:
        for block in key.key_blocks:
            if block.name.startswith('Author'):
                block.mute = True
    for pose in ('legR', 'legL', 'stepR', 'step'):
        assert (work/'motionA'/(pose+'_10.txt')).read_bytes() == (work/'baseline/samples'/(pose+'.txt')).read_bytes()
    review.VIEWS = [(key, label, folder+'/'+pose, *camera)
                    for folder, frames in [('baseline/samples', BASE), ('motionA', MOTION), ('arms/A', REACH)]
                    for key, label, pose, *camera in frames]
    assert set(subset) <= {v[0] for v in VIEWS}
    review.render(work/'gallery'/tag, work, HEIGHT, subset)


STUDIES = {'legR':'Правое колено', 'legL':'Левое колено', 'stepR':'Правый шаг', 'step':'Левый шаг'}
GROUPS = {name: [pose+suffix for suffix in ('Side9', 'Side', 'Side11', 'Front', 'Back', 'Back11')]
                + ([pose+'Back15'] if pose.startswith('step') else [])
          for pose, name in STUDIES.items()}
GROUPS.update({
    'Пояс и таз': ['bindFront', 'bindSide', 'bindBack', 'shiftL', 'shiftRear', 'shiftR'],
    'Кисти': ['relaxed', 'fingers', 'contactL', 'returnL', 'wrist', 'returnR'],
    'Рукава': ['ranked', 'gap', 'armstep', 'both', 'hair', 'holeR', 'holeL'],
    'Idle и Ready': ['idle', 'ready', 'resumed'],
})


def read(path):
    with path.open(newline='', encoding='utf-8-sig') as f:
        return {r['pose']:r for r in csv.DictReader(f)}


def metrics(work, tag):
    cloth = read(work/f'cloth{tag}.csv')
    spots = read(work/f'arms/spots{tag}.csv')
    ranked = read(work/f'arms/reach{tag}.csv')['r66_164']
    gap = read(work/f'arms/gap{tag}.csv')['r66_164']
    info = {}
    for key, _, pose, *_ in VIEWS:
        if key in ('holeR', 'holeL', 'ranked', 'gap', 'hair'):
            row = spots[pose]
            fields = ['p23','p03','p22','armholeSelfR' if key != 'holeL' else 'armholeSelfL',
                      'hair','ribbonHeightR']
            if key in ('ranked', 'gap'):
                row = dict(row, gap_mm=gap['gap_mm'], vertex_gap_mm=ranked['vertex_gap_mm'])
                fields[:0] = ['gap_mm','vertex_gap_mm']
        else:
            row = cloth[pose]
            fields = ['expand','shrink','rear_mm','width_mm','p33','p23','p03','p43']
            if key in GROUPS['Кисти']:
                row = dict(row, p03R=int(row['p03'])-int(row['p03L']))
                fields = ['p03','p03R','p03R_mm','p23','p23L_mm','p33','p43']
        info[key] = {k: float(row[k]) for k in fields}
    tracks = {}
    for prefix, name in STUDIES.items():
        rows = [cloth[f'{prefix}_{t:02d}'] for t in range(21)]
        tracks[name] = {k: [float(r[k]) for r in rows] for k in ('expand','shrink','p33','rear_mm')}
    return dict(values=info, tracks=tracks)


def gallery(work, dest):
    import numpy as np
    from PIL import Image

    keys = [key for group in GROUPS.values() for key in group]
    assert len(keys) == len(set(keys)) == len(VIEWS) and set(keys) == {v[0] for v in VIEWS}
    versions = [metrics(work, tag) for tag in 'AB']
    with (work/'gallery/silhouette.csv').open('w', newline='') as stream:
        table = csv.writer(stream)
        table.writerow(['view', 'area_3b_over_3a', 'iou'])
        for key in keys:
            masks = []
            for tag in 'AB':
                folder = dest/'Views'/('3'+tag)
                folder.mkdir(exist_ok=True, parents=True)
                with Image.open(work/'gallery'/tag/(key+'.png')) as im:
                    assert im.mode == 'RGBA' and im.size == (HEIGHT, HEIGHT)
                    masks.append(np.asarray(im.getchannel('A')) >= 128)
                    im.save(folder/(key+'.webp'), quality=95, method=5)
            a, b = masks
            table.writerow([key, round(b.sum()/a.sum(), 6), round((a & b).sum()/(a | b).sum(), 6)])
    views = {v[0]:v[1:5] for v in VIEWS}
    html = (HERE/'gallery.html').read_text(encoding='utf8')
    for key, item in [('GROUPS',GROUPS), ('VIEWS',views), ('DATA',versions)]:
        html = html.replace('__'+key+'__', json.dumps(item, ensure_ascii=False, separators=(',',':')))
    (dest/'Compare.html').write_text(html, encoding='utf8')
    print('Gallery pairs',len(keys))


if __name__ == '__main__':
    if '--' in sys.argv:
        work, tag, *keys = sys.argv[sys.argv.index('--')+1:]
        render(Path(work).resolve(), tag, keys)
    else:
        gallery(*map(Path, sys.argv[1:]))
