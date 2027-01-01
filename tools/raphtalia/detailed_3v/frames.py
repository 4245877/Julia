"""Expand selected world deltas for views.julia_pose, validating against capture."""
import csv
import sys
import hashlib
import numpy as np
from pathlib import Path


def paths(series):
    return 'holdout' if series.startswith('short') else 'cycles'


def primary(series):
    ticks = set(range(0,1993,36)) | {180,360,480,672,720,960,1008,1248,1296,1488,1608,1788,1968,1992}
    for t in (180,360,480,672):
        for d in (-12,-6,-2,-1,0,1,2,6,12):
            ticks.update((t+d,1968-t-d))
    if series.startswith('arm'):
        t = 480 if series=='armL' else 672
        for i in range(t-15,t+15):
            ticks.update((i,1968-i))
    return sorted(ticks)


def expand(work, series, ticks):
    name=paths(series)
    folder=work/(name+'B')
    nodes=(folder/'nodes.txt').read_text().splitlines()
    assert len(nodes)==73
    fn=folder/(series+'.f32')
    assert fn.read_bytes()==(work/(name+'A')/fn.name).read_bytes()
    frames=np.memmap(fn,dtype='<f4',mode='r').reshape(-1,len(nodes),4,4).transpose(0,1,3,2)
    assert len(frames)==1993
    for tick in sorted(set(ticks)):
        mat=frames[tick]
        file=series+'_'+str(tick)+'.txt'
        s=''.join(n+' '+' '.join(format(float(v),'.10g') for v in m.ravel())+'\n' for n,m in zip(nodes,mat))
        for tag in 'AB':
            path=work/(name+tag)/file
            if path.exists():
                old=path.read_text().splitlines()
                assert [row.split()[0] for row in old]==nodes
                assert np.array_equal(np.array([row.split()[1:] for row in old],'f4').reshape(-1,4,4),mat)
            else:
                path.write_text(s)


def verify(work, mode):
    def rows(path):
        with path.open(newline='') as f:
            return list(csv.DictReader(f))
    def same(a,b):
        assert a.read_bytes()==b.read_bytes(),(a,b)
    if mode=='cycles':
        original=work/'prior'
        for name,num in (('samples',75),('reach',1890),('motion',250),('bends',38)):
            files=list((work/(name+'A')).glob('*.txt'))
            assert len(files)==num
            for f in files:
                same(f,work/(name+'B')/f.name)
        for tag in 'AB':
            for name in ('reach.csv','motion.csv'):
                for group in ('reach','motion','cycles'):
                    same(work/(group+tag)/name, original/'final/reach'/name)
            same(work/('motion'+tag)/'index.csv',original/'motionA/index.csv')
            fk=(work/('reach'+tag)/'globals.f32').read_bytes()
            assert len(fk)==12164*73*64 and hashlib.sha256(fk).hexdigest()=='4582ce85e0f1ef7553b159b31137e0a348afbe29f596af76ef8399ad491982a2'
            assert len({p.read_bytes() for group in ('samples','motion') for p in (work/(group+tag)).glob('*.txt')})==292
            for expected,r in zip([0,0,0,0,0] if tag=='A' else [20,22,41,0,0],rows(work/f'bends{tag}.csv')):
                assert int(r['p43'])==expected
    a,b=[work/(mode+tag) for tag in 'AB']
    for f in ['ticks.csv','nodes.txt']:
        same(a/f,b/f)
    data=rows(b/'ticks.csv')
    for series in dict.fromkeys(r['series'] for r in data):
        take=[r for r in data if r['series']==series]
        assert [int(r['t']) for r in take]==list(range(1993))
        for key,bound in [('leg_v',.8),('leg_a',6),('root_v',.03),('root_a',.06),
                          ('upper_v',1.2),('upper_a',4),('landed_d_mm',.5),('landed_d_deg',.2)]:
            assert max(float(r[key] or 0) for r in take)<=bound,(series,key)
        assert float(take[-1]['return_q_deg'])<.01 and float(take[-1]['return_nodes_mm'])<.05
        assert float(take[480]['lift_mm'])==40 and float(take[672]['lift_mm'])==0
        for r in take[672:1297]:
            assert r['landed_d_mm'] and float(r['forward_mm'])==(80 if mode=='holdout' else 100)
        ticks=primary(series)
        expand(work,series,ticks)
        print(series,len(ticks),flush=True)


if __name__=='__main__':
    verify(Path(sys.argv[1]),sys.argv[2])
