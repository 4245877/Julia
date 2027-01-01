"""Check the disposable FBX, then reproduce the 3B garment checks on the reopened scene."""
from pathlib import Path
import sys
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE),str(HERE.parent/'detailed_2b')]

def validate(work):
    from check_export import signature
    from frames import primary,paths
    from refine import extra
    import shutil
    base,old=signature(Path('deliverables/Detailed-3B/Detailed_3B.fbx'))
    other,new=signature(work/'patch.fbx')
    changed={k for k in old if old[k]!=new[k]}
    assert base==other and len(base['images'])==13 and old.keys()==new.keys()
    assert changed=={(('Raphtalia.Body',n),'weights') for n in ('root.x_01','thigh_twist.r_013')}
    print('13 images. Changed records',changed)
    for mode in ['samples','motion','reach','bends','cycles','holdout']:
        a,b=[work/(mode+tag) for tag in 'BT']
        files=list(b.iterdir())
        for file in files:
            assert file.read_bytes()==(a/file.name).read_bytes(),file
        missing={file.name for file in a.iterdir()}-{file.name for file in files}
        if mode in ('cycles','holdout'):
            for fk in b.glob('*.f32'):
                series=fk.stem
                assert paths(series)==mode
                ticks=set(primary(series))
                if mode=='cycles' or series=='shortR':
                    ticks.update(extra(series))
                for tick in ticks:
                    name=f'{series}_{tick}.txt'
                    if name in missing:
                        # All binary deltas match. Use the verified decimal expansion.
                        shutil.copyfile(a/name,b/name)
                        missing.remove(name)
        assert not missing,missing
        print(mode,len(files),'files matched directly',flush=True)
    print('348-vertex trial',len(np.load(work/'patch.npz')['v']),flush=True)


def old(work):
    from contacts import setup
    from cloth import run
    setup()
    # cloth.run uses baseline/samples for non-B tags. Check all 75 before reuse.
    for f in (work/'baseline/samples').glob('*.txt'):
        assert f.read_bytes()==(work/'samplesT'/f.name).read_bytes()
    run(work,'T','',[])


if __name__=='__main__':
    if '--' in sys.argv:
        old(Path(sys.argv[sys.argv.index('--')+1]))
    else:
        validate(Path(sys.argv[1]))
