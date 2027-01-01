"""Use the unchanged 3B scanner and the union from Measurements.zip."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
from contacts import setup
from arms import replay

work,tag=sys.argv[sys.argv.index('--')+1:]
work=Path(work)
setup()
replay(work,'reach'+tag,work/('samples'+tag))
