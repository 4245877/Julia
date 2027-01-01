"""Paired Cycles views using the 2B studio, cameras and offline gallery template."""
import csv
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/'detailed_2b'))
import review


def series(i, label, ticks, az, cx):
    return [(f'r{i}_{t}', f'{label} · {i}/{t}', f'r{i}_{t}', az, .93, cx, 0, 1.) for t in ticks]


SEQUENCES = [
    series(33, 'L · до −70°', [0, 117, 156, 204, 247], 89, .17),
    series(29, 'L · обход', [0, 91, 96, 113, 114, 115, 116, 233, 340, 445], 132, .14),
    series(66, 'R · Ranked', [0, 96, 120, 123, 144, 164, 177], -136, -.12),
    series(74, 'R · до +70°', [0, 117, 192, 204, 210, 247], -92, -.18),
    series(67, 'R · обход', [0, 125, 251, 370, 445, 463], -125, -.18),
]
EXTRA = [
    *series(28, 'L · Ranked', [177], 118, .16),
    *series(7, 'L · удержание', [43], 89, .17),
    *series(42, 'R · удержание', [43], -92, -.18),
    ('wristL', 'Манжета L · 33/247', 'r33_247', 43, .47, .218, -.15, .985),
    ('wristR', 'Манжета R · 42/43', 'r42_43', -57, .47, -.218, -.15, .985),
    ('r34_87', 'L · грудь и ключица · 34/87', 'r34_87', 53, .99, .14, -.05, 1.14),
    ('r75_69', 'R · грудь и ключица · 75/69', 'r75_69', -92, .93, -.18, 0, 1.),
    ('r75_151', 'R · прядь и рукав · 75/151', 'r75_151', -92, .93, -.18, 0, 1.),
    ('r68_0', 'R · прядь при сгибе · 68/0', 'r68_0', -92, .93, -.18, 0, 1.),
    ('r31_192', 'L · отложенная цель · 31/192', 'r31_192', 89, .93, .17, 0, 1.),
    ('r70_192', 'R · новый маршрут · 70/192', 'r70_192', -92, .93, -.18, 0, 1.),
]
DYNAMIC = sum(SEQUENCES, []) + EXTRA
CONTROL = [v for v in review.VIEWS if v[0] in """
bind relaxed side idle tick472 ready tick872 resumed torso armpit rCuff lCuff forward50 forward
lateral elbows roll reverse wrist rReach legL legR step stepR author raw
""".split()]
CONTROL.insert(CONTROL.index(next(v for v in CONTROL if v[0] == 'forward')),
               ('forward75', 'Вперёд · 75°', 'forward75', 53, 2.01, 0, -.07, .91))
CONTROL.extend([
    ('holeR', 'Пройма R · вперёд 75°', 'forward75', -98, .59, -.115, -.02, 1.225),
    ('holeL', 'Пройма L · в стороны 78°', 'lateral', 0, .59, .115, -.02, 1.225),
])
VIEWS = DYNAMIC + CONTROL


def render(work, tag, subset):
    # Render the two frame-3 views before FK replay detaches the action.
    for block, path in [(CONTROL, work/'baseline/samples'), (sum(SEQUENCES, []), work/'denseB'), (EXTRA, work/'B')]:
        review.VIEWS = [v for v in block if not subset or v[0] in subset]
        if review.VIEWS:
            review.render(work/'images'/tag, path, 832, [])


if __name__ == '__main__' and '--' in sys.argv:
    work, tag, *keys = sys.argv[sys.argv.index('--')+1:]
    render(Path(work).resolve(), tag, keys)


NOTES = {
    'r33': 'Следите за белым полотном над красными складками и концом ленты. В 2Б край проходит сквозь хакама.',
    'r29': 'При обходе левая кисть согнута на 28°. На такте 233 рука останавливается перед вторым отрезком пути.',
    'r66': 'В Ranked правый локоть смещается к телу. Проверьте линию канта рядом с хвостом. Пряди оставлены в кадре.',
    'r66_164': 'Самое тесное сближение в 3А на шести траекториях. Ближайшая вершина правого рукава в 4,58 мм от хакама. Между рёбрами расстояние может быть меньше.',
    'r74': 'Вращение вправо. Сравните длину видимой отделки, форму манжеты и высоту ленты.',
    'r67': 'Остановка в обходной точке на такте 251. Обратите внимание на вторую половину движения.',
    'r28': 'Контроль с другой стороны. В этом положении Ranked слева контакт с хакама отсутствовал и в 2Б.',
    'r75': 'Одновременно работают грудь, ключица, плечо, локоть и кисть. Показан промежуточный такт.',
    'r75_151': 'В конце движения задняя прядь сильнее пересекает правый рукав. Сравните её с белым полотном и красным кантом.',
    'r68_0': 'Самый большой прирост числа пар между кимоно и прядями в расширенной выборке.',
    'wristL': 'Левая манжета при повороте предплечья на −70°. Край около запястья следует за кистью сильнее, чем свисающая часть.',
    'wristR': 'Правая манжета. На границе с кожей остаются пересечения. В 3А на две пары больше.',
    'holeR': 'В правой пройме на подъёме вперёд до 75° стало больше внутренних пересечений. Видимая складка зависит от ракурса.',
    'holeL': 'Складка под левой рукой при отведении сохраняется. Здесь виден и тёмный участок внутренней поверхности ткани.',
    'forward75': 'Контроль промежуточного подъёма. В правой пройме число пересечений увеличилось.',
    'rReach': 'Кисти достигают двух целей. Часть правого рукава проходит через волосы.',
    'bind': 'Изменилась форма свободных краёв. Нулевой A50 здесь следует из выбора базы.',
    'relaxed': 'Статическая Relaxed отличается от процедурного Idle. Кисти входят в складки, сохраняется контакт левого рукава.',
    'lateral': 'Высокое отведение. Под левой рукой видна тёмная складка. Свободные края поднимаются вместе с руками.',
    'forward': 'При высоком подъёме сохраняются заломы в проймах.',
    'elbows': 'Оба локтя согнуты на 85°. Проверьте разницу высоты концов лент.',
    'author': 'Эталон v9 восстановлен ключами Blender. В FBX эти коррекции отсутствуют.',
    'raw': 'Тот же авторский кадр с отключёнными ключами. Поза выходит за пределы профиля.',
}


def gallery(work, dest):
    import numpy as np
    from PIL import Image
    from ticks import read

    measurements, paths = [], {}
    for tag in 'BC':
        rows = {r['pose']: r for r in read(work/(tag+'.csv'))}
        for item in read(work/f'path{tag}.csv'):
            i, t = item['id'], int(item['tick'])
            path = paths.setdefault(i, [[], []])['BC'.index(tag)]
            assert len(path) == t
            path.append(int(item['p23']))
            rows.setdefault(f'r{i}_{t}', item)
        measurements.append(rows)
    pairs = {}
    assert len(set(v[0] for v in VIEWS)) == len(VIEWS)
    with (work/'silhouette.csv').open('w', newline='') as stream:
        table = csv.writer(stream)
        table.writerow(['view', 'area_3a_over_2b', 'iou'])
        for key, _, pose, *_ in VIEWS:
            masks = []
            for tag, version in zip('BC', ['2B', '3A']):
                folder = dest/'Views'/version
                folder.mkdir(exist_ok=True, parents=True)
                with Image.open(work/'images'/tag/(key+'.png')) as im:
                    assert im.mode == 'RGBA' and im.size == (832, 832)
                    masks.append(np.asarray(im.getchannel('A')) >= 128)
                    im.save(folder/(key+'.webp'), quality=95, method=5)
            a, b = masks
            table.writerow([key, round(b.sum()/a.sum(), 6), round((a & b).sum()/(a | b).sum(), 6)])
            if isinstance(pose, int):
                continue
            keys = ('a50', 'p23', 'p22', 'p02', 'p03', 'p21', 'hair', 'p43', 'a50L', 'a50R',
                    'a50cuffL', 'a50cuffR', 'armholeSelfL', 'armholeSelfR')
            pairs[pose] = {k: [int(m[pose][k]) for m in measurements] for k in keys if k in measurements[0][pose]}
    template = (HERE.parent/'detailed_2b/gallery.html').read_text(encoding='utf8')
    style = template.split('<style>')[1].split('</style>')[0]
    html = (HERE/'gallery.html').read_text(encoding='utf8').replace('__STYLE__', style)
    for k, value in [('VIEWS', VIEWS), ('METRICS', pairs), ('PATHS', paths), ('NOTES', NOTES)]:
        html = html.replace('__'+k+'__', json.dumps(value, ensure_ascii=False, separators=(',', ':')))
    (dest/'Compare.html').write_text(html, encoding='utf8')
    print('Gallery pairs', len(VIEWS))


if __name__ == '__main__' and '--' not in sys.argv:
    gallery(*map(Path, sys.argv[1:]))

