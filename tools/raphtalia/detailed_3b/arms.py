"""Run from the repo root after --samples and --reach. Reuse the audited 3A lists."""
import argparse
import csv
from pathlib import Path
import subprocess
import sys
from zipfile import ZipFile

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / k) for k in ('detailed_3a', 'detailed_2b')]
from ticks import read

ARCHIVE = 'build/maintenance-audit/detailed-3a.zip'


def probe(work, tag, asset, blender, sculpture):
    from verify import log, sha

    root = work/'arms'
    runs = work/('baseline' if tag == 'A' else 'final')
    folder = root/tag
    folder.mkdir(parents=True)
    with ZipFile(ARCHIVE) as archive:
        if tag == 'A':
            for name in ('ticks.txt', 'dense.txt', 'index.csv'):
                (root/name).write_bytes(archive.read(name))
            keys = dict.fromkeys(archive.read('ticks.txt').splitlines() + archive.read('dense.txt').splitlines())
            assert len(keys) == 1890
            (root/'union.txt').write_bytes(b'\r\n'.join(keys) + b'\r\n')
        with (root/f'{tag}.log').open('xb') as stream:
            subprocess.run(['build/vs-release/tools/julia_detailed_2a.exe', asset.with_suffix('.fbx'),
                            folder, '--reach', root/'union.txt'], stdout=stream, check=True)
        cpu = log(root/f'{tag}.log')
        assert len(cpu) == 1890
        for name in ('reach.csv', 'motion.csv'):
            assert archive.read(name) == (folder/name).read_bytes() == (runs/'reach'/name).read_bytes()
        assert (folder/'globals.f32').stat().st_size == 12164*73*16*4
        assert sha(folder/'globals.f32') == archive.read('fk.sha256').decode().split()[0]
        for directory, count in ((folder, 1890), (runs/'samples', 75)):
            files = list(directory.glob('*.txt'))
            assert len(files) == count
            for file in files:
                assert file.read_bytes() == archive.read('matrices/'+file.name), file.name
        print(tag, 'Matched 12164 FK records, 1890 Reach and 75 sample deltas', flush=True)
    flags = [blender, '-b', '--factory-startup', '-noaudio', '--disable-autoexec', '--python-exit-code', '1']
    if tag == 'A':
        subprocess.run([*flags, 'deliverables/Detailed-2A/Detailed_2A.blend',
                        '-P', HERE.parent/'detailed_2b/prepare.py', '--', 'extract', root, sculpture], check=True)
    subprocess.run([*flags, asset.with_suffix('.blend'), '-P', __file__, '--', root, tag, runs/'samples'], check=True)
    summary(root, tag)


def write_rows(file, rows):
    with file.open('x', newline='') as fp:
        writer = csv.DictWriter(fp, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def clearance(p, sleeve, skirt):
    """At 66/164 test vertex-face in both directions and edge interiors, in mm."""
    import numpy as np
    from measure import tree

    points = p.tolist()
    a, b = tree(points, sleeve), tree(points, skirt)
    assert not a.overlap(b)
    distance, u, v = float('inf'), None, None
    for f, other, reverse in ((sleeve, b, False), (skirt, a, True)):
        for idx in np.unique(f):
            q, _, _, d = other.find_nearest(points[idx], distance + .001)
            if q is not None and d < distance:
                distance = d
                u, v = (q, p[idx]) if reverse else (p[idx], q)
    # Any closer edge must intersect the sphere centred on the sleeve edge
    # midpoint with radius half its length plus the current separation.
    edges = np.unique(np.sort(sleeve[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2)), axis=0)
    candidates = []
    for i, j in edges:
        middle = (p[i]+p[j])*.5
        radius = np.linalg.norm(p[i]-middle) + distance + .001
        for _, _, face, _ in b.find_nearest_range(middle, radius):
            for k, l in zip(skirt[face], np.roll(skirt[face], 1)):
                candidates.append((i, j, k, l))
    # Parallel segments are covered by the preceding vertex/face tests.
    if candidates:
        x, y, z, w = p[np.array(candidates)].transpose(1, 0, 2)
        s, t = y-x, w-z
        n = np.cross(s, t)
        dot = lambda a, b: np.einsum('ij,ij->i', a, b)
        den = dot(n, n)
        den[den == 0] = np.nan
        a1, a2 = dot(np.cross(z-x, t), n)/den, dot(np.cross(z-x, s), n)/den
        inside = (a1 > 0) & (a1 < 1) & (a2 > 0) & (a2 < 1)
        first, second = x + s*a1[:, None], z + t*a2[:, None]
        d = np.where(inside, np.linalg.norm(first-second, axis=1), np.inf)
        i = np.argmin(d)
        if d[i] < distance:
            distance, u, v = d[i], first[i], second[i]
    print('66/164 right sleeve to hakama (mm)', distance, u, v, flush=True)
    return dict(pose='r66_164', gap_mm=round(float(distance), 4),
                **{key+axis: round(float(val), 3) for key, point in [('sleeve', u), ('hakama', v)]
                   for axis, val in zip('XYZ', point)})


def replay(root, tag, samples):
    import bpy
    import numpy as np
    from dense import vertex_gap
    from measure import pairs, stats, tree
    from prepare import BODY, RIG, HAIR, OBJECTS, REFERENCE, evaluated, geometry, views

    bpy.context.scene.frame_set(1)
    views.arm = arm = bpy.data.objects[RIG]
    arm.animation_data_clear()
    body = bpy.data.objects[BODY]
    hair = [bpy.data.objects[k] for k in HAIR]
    for name in OBJECTS:
        assert bpy.data.objects[name].data.shape_keys.key_blocks[REFERENCE].value == 0
    data = np.load(root/'data.npz')
    tri, mat = geometry(body)
    assert np.array_equal(tri, data['tri0']) and np.array_equal(mat, data['mat0'])
    ref, art = evaluated(body), data['art']
    tris = [tri[mat == i] for i in range(5)]
    material = np.zeros(len(ref), int)
    for i in (3, 2, 1, 4, 0):
        material[tris[i]] = i
    k, h = tris[2:4]
    masks = [(data['mask'+s][k].mean(1) > .5) & (material[k] == 2).all(1) for s in 'LR']
    assert [m.sum() for m in masks] == [17690, 20038]
    sleeves = [np.unique(k[m]) for m in masks]
    tips = [v[art[v, 2] < z] for v, z in zip(sleeves, (845, 1180))]
    x, y, z = data['x0'][k].mean(1).T
    patch = (abs(abs(x)-108) < 42) & (abs(y) < 72) & (z > 1160) & (z < 1270)
    holes = [patch & (x > 0), patch & (x < 0)]
    skirt_ids = np.unique(h)
    skirt = None

    def overlaps(p, index):
        # A conservative height filter, including triangles crossing either bound.
        faces = tris[index]
        z = p[faces, 2]
        subset = faces[(z.min(1) <= top) & (z.max(1) >= bottom)]
        ids, local = np.unique(subset.ravel(), return_inverse=True)
        mesh = tree(p[ids].tolist(), local.reshape(-1, 3))
        return len(pairs(mesh, skirt, subset, h))

    expanded = {row['pose']: row['required'] for row in read(root/'index.csv')}
    dense = {'r'+line.replace(' ', '_') for line in (root/'dense.txt').read_text().splitlines()}
    cache, records, active = {}, [], {}
    for name in dense:
        key = (root/tag/(name+'.txt')).read_bytes()
        active.setdefault(key, set()).add(int(int(name[1:].split('_')[0]) >= 39))
    for line in (root/'union.txt').read_text().splitlines():
        i, t = map(int, line.split())
        name = f'r{i}_{t}'
        file = root/tag/(name+'.txt')
        key = file.read_bytes()
        if key not in cache:
            views.julia_pose(file)
            p = (evaluated(body)*.001).astype('f4')
            if skirt is None or not np.array_equal(p[skirt_ids], base):
                base = p[skirt_ids]
                skirt = tree(base.tolist(), np.searchsorted(skirt_ids, h))
                bottom, top = base[:, 2].min(), base[:, 2].max()
            hits = overlaps(p, 2)
            # Same transforms can be reused by different scenarios. Keep both tip
            # positions, and compute the gap for either active sleeve if necessary.
            gaps = {side: vertex_gap(skirt, p[sleeves[side]], top)
                    for side in active.get(key, ()) if not hits}
            centers = [(p[v].astype(float).mean(0)*1000).round(6) for v in tips]
            cache[key] = (hits, overlaps(p, 0), centers, gaps)
        p23, p03, centers, gaps = cache[key]
        side = int(i >= 39)
        records.append(dict(pose=name, required=expanded.get(name, '0'), expanded=int(name in expanded),
                            dense=int(name in dense), p23=p23, p03=p03,
                            vertex_gap_mm=gaps.get(side, '') if name in dense else '',
                            **dict(zip(('tipX_mm', 'tipY_mm', 'tipZ_mm'), centers[side]))))
        if len(records) % 200 == 0:
            print(tag, len(records), flush=True)
    write_rows(root/f'reach{tag}.csv', records)
    print(tag, len(records), 'keys,', len(cache), 'distinct FK samples')
    checks = []
    for name in ('bind', 'forward75', 'lateral', 'elbows', 'reach', 'r33_204', 'r33_247',
                 'r66_164', 'r66_177', 'r68_0', 'r74_210', 'r75_151'):
        views.julia_pose((root/tag if name in expanded or name in dense else samples)/(name+'.txt'))
        p = evaluated(body)
        if name == 'r66_164':
            write_rows(root/f'gap{tag}.csv', [clearance(p, k[masks[1]], h)])
        row = stats(name, p, hair, ref, tris, masks, holes, art, arm)
        row['hair'] = sum(row[key] for key in HAIR)
        checks.append(row)
    write_rows(root/f'spots{tag}.csv', checks)


def summary(root, tag):
    records = read(root/f'reach{tag}.csv')
    for group, count in [('required', 74), ('expanded', 340), ('dense', 1762)]:
        subset = [r for r in records if r[group] == '1']
        assert len(subset) == count
        for key in ('p23', 'p03'):
            print(tag, group, count, key, sum(int(r[key]) > 0 for r in subset))
        assert all(int(r['p23']) == 0 for r in subset)
    for i in (28, 29, 33, 66, 67, 74):
        gaps = [(float(r['vertex_gap_mm']), r['pose']) for r in subset if r['pose'].startswith(f'r{i}_')]
        print(tag, len(gaps), 'closest sleeve vertex (mm)', min(gaps))
    if tag == 'A':
        with ZipFile(ARCHIVE) as z:
            previous = {'r'+r['id']+'_'+r['tick']: r for r in csv.DictReader(z.read('pathC.csv').decode().splitlines())}
        assert len(previous) == 1762
        for row in subset:
            assert all(row[key] == previous[row['pose']][key]
                       for key in ('p23', 'tipX_mm', 'tipY_mm', 'tipZ_mm', 'vertex_gap_mm'))
    else:
        assert records == read(root/'reachA.csv')
        assert read(root/'spotsB.csv') == read(root/'spotsA.csv')
        assert read(root/'gapB.csv') == read(root/'gapA.csv')


if __name__ == '__main__':
    if '--' in sys.argv:
        root, tag, samples = sys.argv[sys.argv.index('--')+1:]
        replay(Path(root), tag, Path(samples))
    else:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument('work', type=Path)
        parser.add_argument('tag', choices=['A', 'B'])
        parser.add_argument('asset', type=Path)
        parser.add_argument('--blender', default=r'C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe')
        parser.add_argument('--sculpture', default=r'F:\Work\Raphtalia Model\Raphtalia_v9.blend')
        probe(**vars(parser.parse_args()))
