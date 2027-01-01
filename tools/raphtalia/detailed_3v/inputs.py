"""Hash the installed inputs, extract only compact reference records."""
from pathlib import Path
from zipfile import ZipFile
import hashlib
import sys

def digest(path):
    with path.open('rb') as fp:
        return hashlib.file_digest(fp,'sha256').hexdigest()

def check(work):
    with ZipFile('deliverables/Detailed-3B/Measurements.zip') as archive:
        for line in archive.read('resources.sha256').decode().splitlines():
            sha,name=line.split('  ')
            if name.endswith('.f32'):
                continue
            folder=Path('tools/raphtalia/detailed_3b')
            if name.startswith('Detailed_3'):
                folder=Path('deliverables/Detailed-3'+name[10])
            elif name.endswith('.exe'):
                folder=Path('build/vs-release/tools')
            assert digest(folder/name)==sha,name
        for key in ['arms/union.txt','final/reach/motion.csv','final/reach/reach.csv',
                    'motionA/index.csv','clothA.csv','clothB.csv']:
            archive.extract(key,work/'prior')
        for key in ['dense.txt','union.txt','index.csv']:
            (work/key).write_bytes(archive.read('arms/'+key))

if __name__=='__main__':
    check(Path(sys.argv[1]))
