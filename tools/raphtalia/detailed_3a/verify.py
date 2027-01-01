"""Compare FBX records and the unmodified Julia trials before publishing results."""
from collections import Counter
import csv
import hashlib
from pathlib import Path
import re
import sys
from zipfile import ZipFile

import numpy as np

from ticks import read
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'detailed_2b'))
from check_export import signature


def sha(file):
    with file.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def payload(old, new):
    ca, a = signature(old)
    cb, b = signature(new)
    assert ca == cb and a.keys() == b.keys()
    changed = [k for k in a if a[k] != b[k]]
    geometric = [k for k in changed if k[1] != 'weights']
    clusters = [k[0] for k in changed if k[1] == 'weights']
    print('Changed arrays', geometric, 'clusters', clusters)
    assert {k[1] for k in geometric} == {'vertices', 'normal'}
    assert {k[0] for k in geometric} == {k[0] for k in clusters} == {'Raphtalia.Body'}
    assert len(ca['images']) == 13
    print('Matching polygons, UV, material assignments, morph arrays, bind matrices and',
          len(ca['images']), 'embedded images')
    print('FBX SHA-256', sha(old), sha(new))


def motion(folder, dense=False):
    ref = folder/'baseline/reach'
    runs = [folder/'final/reach', folder/'B', folder/'C']
    if dense:
        runs += [folder/'denseB', folder/'denseC']
    for name in ('reach.csv', 'motion.csv'):
        expected = sha(ref/name)
        assert all(sha(r/name) == expected for r in runs)
        assert sha(Path('build/maintenance-audit/2v/finalB')/name) == expected
    states = read(ref/'reach.csv')
    assert all(r['ok'] == '1' for r in states)
    assert Counter(r['state'] for r in states) == {'succeeded': 72, 'failed': 2, 'cancelled': 2}
    assert all(r['reason'] == 'outside geometric shell' for r in states if r['state'] == 'failed')
    rows = len(read(ref/'motion.csv'))
    g = folder/'B/globals.f32'
    assert g.stat().st_size == rows*73*16*4
    assert all(sha(r/'globals.f32') == sha(g) for r in runs[1:])
    print('Reach 76/76, identical CSV and FK', rows, 'x 73 matrices', sha(g))

    def compare(a, b, wanted):
        files = {f.name for f in a.glob('*.txt')}
        assert len(files) == wanted and files == {f.name for f in b.glob('*.txt')}
        assert all((a/name).read_bytes() == (b/name).read_bytes() for name in files)
        print('Matched', len(files), 'sets of node deltas', b.name)
    compare(folder/'baseline/samples', folder/'final/samples', 75)
    with ZipFile('build/maintenance-audit/detailed-2b.zip') as z:
        for file in (folder/'baseline/samples').glob('*.txt'):
            assert file.read_bytes() == z.read('B/julia/'+file.name)
    compare(folder/'B', folder/'C', len(read(folder/'index.csv')))
    if dense:
        compare(folder/'denseB', folder/'denseC', len((folder/'dense.txt').read_text().splitlines()))


def log(path):
    data = path.read_bytes()
    decoded = data.decode('utf-16' if data.startswith(b'\xff\xfe') else 'utf-8-sig')
    assert 'fingerprint=3095261024504795267' in decoded and 'triangles=557338' in decoded
    assert 'rig=Detailed.2A' in decoded and 'bound=Detailed_2A/experimental' in decoded
    assert 'nodes=73 palette=67' in decoded and 'textures=21/21' in decoded
    assert 'bones=61 finger_bones=30' in decoded and 'joints=20 dofs=46 followers=6' in decoded
    return dict(re.findall(r'(\w+) area50=(\d+)', decoded))


def combined(folder, tag):
    dest = folder/(tag+'.csv')
    index = {r['pose']: r for r in read(folder/'index.csv')}
    table = {r['pose']: r for i in (0, 1) for r in read(folder/f'{tag}-{i}.csv')}
    cpu = log(folder/('base.log' if tag == 'B' else 'final.log'))
    assert len(cpu) == 75
    cpu.update(log(folder/f'{tag}.log'))
    assert cpu.keys() == table.keys() and len(cpu) == len(index)+75 == 415
    if tag == 'B':
        assert sum(int(table[n]['p23']) > 0 for n in index if index[n]['required'] == '1') == 13
        assert table['r66_177']['p22'] == '1029' and cpu['r74_247'] == '995'
        for n, v in {'r33_247': 997, 'r29_0': 875, 'r29_115': 993, 'r29_233': 0,
                     'r66_177': 751, 'r74_247': 586, 'r7_43': 875, 'r42_43': 213}.items():
            assert int(table[n]['p23']) == v
    else:
        assert not any(int(table[n]['p23']) for n in index)
        for old in read(folder/'B.csv'):
            new = table[old['pose']]
            assert all(old[k] == new[k] for k in ('p00', 'p03', 'p31', 'p33', 'p43'))
            assert int(new['p23']) <= int(old['p23'])
    with dest.open('w', newline='') as f:
        for n in [*index, *sorted(table.keys()-index.keys())]:
            row = dict(table[n], a50=cpu[n])
            row['hair'] = sum(int(row['Hair.'+k]) for k in ('Back', 'Side.L', 'Side.R'))
            writer = csv.DictWriter(f, fieldnames=row)
            if not f.tell():
                writer.writeheader()
            writer.writerow(row)
    return table


def sweep(folder, tag, table):
    cpu = log(folder/f'dense{tag}.log')
    knots = read(folder/f'dense-{tag}.csv')
    assert len(cpu) == len(knots) == 1762
    for row in knots:
        name = 'r'+row['id']+'_'+row['tick']
        if name in table:
            assert row['p23'] == table[name]['p23']
        row['a50'] = cpu[name]
    with (folder/f'path{tag}.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=knots[0])
        writer.writeheader()
        writer.writerows(knots)
    for i in (28, 29, 33, 66, 67, 74):
        seq = [r for r in knots if int(r['id']) == i]
        assert [int(r['tick']) for r in seq] == list(range(len(seq)))
        hits = np.array([int(r['p23']) for r in seq])
        if tag == 'C':
            assert not hits.any()
        gaps = [(float(r['vertex_gap_mm']), int(r['tick'])) for r in seq if r['vertex_gap_mm']]
        tip = np.array([[float(r['tip'+c+'_mm']) for c in 'XYZ'] for r in seq])
        print(tag, i, len(seq), 'contact ticks, peak, tick', np.count_nonzero(hits), hits.max(),
              hits.argmax(), 'max tip step, 2nd difference mm',
              *[round(np.linalg.norm(np.diff(tip, n=k, axis=0), axis=1).max(), 4) for k in (1, 2)],
              'smallest vertex gap mm, tick (p23=0)', min(gaps, default=None))


if __name__ == '__main__':
    folder, dest = map(Path, sys.argv[1:3])
    payload(Path('deliverables/Detailed-2B/Detailed_2B.fbx'), dest/'Detailed_3A.fbx')
    motion(folder, '--dense' in sys.argv)
    if '--metrics' in sys.argv:
        for tag in 'BC':
            table = combined(folder, tag)
            if '--dense' in sys.argv:
                sweep(folder, tag, table)
