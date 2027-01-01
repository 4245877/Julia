"""Join the 2V records before requesting FK. Units here are ticks at 120 Hz."""
import csv
from pathlib import Path
import sys


def read(file):
    with file.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def select(work):
    base = work/'baseline/reach'
    summary = {int(r['id']): r for r in read(base/'reach.csv')}
    motion = {(int(r['id']), int(r['tick'])): r for r in read(base/'motion.csv')}
    assert len(summary) == 76 and len(motion) == 12088 + 76  # plus the initial states
    assert all(v['ok'] == '1' for v in summary.values())
    last = {i: int(v['ticks']) for i, v in summary.items()}
    source = read(Path('build/maintenance-audit/2v/poses.csv'))
    required = []
    for r in source:
        key = i, tick = int(r['id']), int(r['tick'])
        assert all(r[k] == v for k, v in motion[key].items())
        assert all(r[k] == summary[i][k] for k in ('case', 'side', 'effector'))
        required.append(key)
    assert len(required) == 60 and len({i for i, t in required}) == 22
    required.extend((i, last[i]) for i in (6, 9, 44, 47, 28, 66, 35, 38, 73, 76))
    required.extend([(29, 115), (29, 340), (67, 125), (67, 370)])
    assert len(set(required)) == 74
    keys = set(required)
    # Sample the executed path on either side of the reversals and the bypass.
    for i in (28, 29, 33, 66, 67, 74, 34, 75, 8, 46, 30, 68, 31, 70, 35, 76):
        keys.update((i, t) for t in range(0, last[i], 12 if i in (28, 29, 33, 66, 67, 74) else 32))
        keys.add((i, last[i]))
    for i, t in required:
        if i in (7, 42, 28, 29, 33, 66, 67, 74, 9, 44):
            keys.update((i, q) for q in range(t-2, t+3) if (i, q) in motion)
    with (work/'ticks.txt').open('x') as f, (work/'index.csv').open('x', newline='') as table:
        writer = csv.writer(table)
        writer.writerow(['pose', 'id', 'tick', 'side', 'case', 'roll', 'required'])
        for i, t in required + sorted(keys - set(required)):
            print(i, t, file=f)
            writer.writerow([f'r{i}_{t}', i, t, summary[i]['side'], summary[i]['case'],
                             motion[i,t]['roll'], int((i,t) in required)])
    with (work/'dense.txt').open('x') as f:
        for i, t in motion:
            if i in (28, 29, 33, 66, 67, 74):
                print(i, t, file=f)
    print('Selected', len(keys), 'including', len(required))


if __name__ == '__main__':
    select(Path(sys.argv[1]))
