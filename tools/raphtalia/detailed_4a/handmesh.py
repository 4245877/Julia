"""Read Julia's welded hand vertices in bind order, use Blender's triangles as a cross-check."""
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree


def unit(v):
    return v/np.maximum(np.linalg.norm(v,axis=-1,keepdims=True),1.e-12)


def basis(heads, ends, s):
    y = unit(ends[30+s]-heads[30+s])
    x = unit(np.cross(y, [1,0,0]))
    return np.stack((x,y,(2*s-1)*np.cross(x,y)),axis=1)


def cpu(path):
    x = np.fromfile(path,'<f4').reshape(-1,3).astype(float)*1000
    return x[:,[0,2,1]]*[1,-1,1]


class Mesh:
    def __init__(self, path):
        self.path=Path(path)
        a = np.load(self.path/'surface.npz')
        self.__dict__.update(a)
        self.b = [basis(self.heads,self.ends,s) for s in (0,1)]
        raw=cpu(self.path/'bind.f32')
        err,self.order=cKDTree(raw).query(self.x)
        assert err.max()<.02 and len(np.unique(self.order))==len(raw)==len(self.x),err.max()
        self.side=(self.x[:,0]<0).astype(int)

    def pose(self,name):
        return cpu(self.path/(name+'.f32'))[self.order]

    def local(self,x,s):
        return (x-self.heads[30+s])@self.b[s]

    def hand(self,name,s):
        return self.local(self.pose(name),s)
