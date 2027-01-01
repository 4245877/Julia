"""Static paint field, distances in 3A bind millimetres. No pose inputs."""
from pathlib import Path
import sys
import numpy as np
from scipy.spatial import cKDTree
from scipy.ndimage import gaussian_filter, map_coordinates


def fade(t):
    t = np.clip(t,0,1)
    return t*t*(3-2*t)


def filter_field(q, w, sigma):
    # Smooth the influence of neighbouring pleats together, even across UV seams.
    grid = (q-q.min(0)).T / 9
    ijk = tuple(grid.round().astype(int))
    shape = tuple(np.ceil(grid.max(1)).astype(int)+1)
    flat = np.ravel_multi_index(ijk,shape)
    def blur(a):
        volume = np.bincount(flat,weights=a,minlength=np.prod(shape)).reshape(shape)
        values = gaussian_filter(volume, sigma/9, mode='constant', truncate=3)
        return map_coordinates(values,grid,order=1)
    norm = blur(np.ones(len(q)))
    return np.stack([blur(c)/norm for c in w.T],axis=1)


def fit(data, case):
    tri, mat, w, x = [data[k] for k in ('tri','mat','w','x')]
    v = np.unique(tri[mat==3])
    shared = np.intersect1d(v,tri[mat!=3])
    v = v[x[v,2]<850]
    q = x[v]
    u,y,z = q.T
    groups = [21,22,23,24,48,49,50]
    assert list(data['names'][groups]) == ['root.x_01','thigh_twist.l_07','thigh_stretch.l_02',
        'leg_stretch.l_03','thigh_twist.r_013','thigh_stretch.r_08','leg_stretch.r_09']
    old = w[v][:,groups].astype(float)
    d = cKDTree(x[np.unique(tri[mat==4])]).query(q)[0]
    seam = cKDTree(x[shared]).query(q)[0]
    g = filter_field(q,old,32)
    follow = fade((850-z)/65)*fade(seam/42)*fade((d-10)/46)
    smooth = g.copy()
    # Protect the tight fold over the upper thigh.
    def falloff(pos, radius):
        return np.exp(-.5*np.square((q-pos)/radius).sum(1))
    bias = falloff([-85,-135,675],[63,54,68])*.095
    g[:,4] += bias*g[:,0]
    g[:,0] *= 1-bias
    # Lower edge and lateral folds
    broad, relief = .76,.15
    right = fade((-u+125)/220)
    back = fade((y-40)/195)
    # More space behind the rising knee. Smooth over a wider radius here.
    free = fade((-u+15)/135)*fade((y+145)/138)
    free += fade((u-145)/100)*fade((y+105)/112)*fade((710-z)/155)
    g += (filter_field(q,old,68)-g)*(free*broad)[:,None]
    follow += (fade((845-z)/100)*fade(seam/45)*fade((d-10)/37)-follow)*free
    follow *= 1-.85*falloff([0,-240,720],[48,55,70])
    # Keep the hand clearance carved into 2B.
    hold = fade((z-675)/76)*fade((-u-50)/65)
    follow *= 1-hold
    damp = fade((665-z)/370)*(.45*back+.38*right)
    hip = relief*falloff([-166,30,630],[85,115,110])
    target = g*((1-damp)*(1-hip))[:,None]
    target[:,0] += 1-target.sum(1)
    field = old + (target-old)*follow[:,None]
    # Two controls: smoothing alone and excess pelvic support near the hand.
    if case == 'smooth':
        follow = fade((850-z)/65)*fade(seam/42)*fade((d-10)/46)
        field = old + (smooth-old)*follow[:,None]
    elif case == 'hip':
        adjust = .5*hold*fade((d-3)/15)*fade(seam/35)
        field *= (1-adjust)[:,None]
        field[:,0] += 1-field.sum(1)
        follow = np.maximum(follow,adjust)
    elif case not in ('fit','hard'):
        raise ValueError(case)
    # Drop the weakest channels before normalisation.
    a = np.argsort(-field,axis=1)
    if case=='fit':
        # Taper competing weak channels on the rear centre pleat before truncation.
        cutoff = np.take_along_axis(field,a[:,4:5],axis=1)
        gain = fade((y-42)/58)*fade((123-abs(u))/65)
        field *= 1-gain[:,None]*(1-fade((field-cutoff)/.035))
    np.put_along_axis(field,a[:,4:],0,axis=1)
    field[field<1e-5] = 0
    field /= field.sum(1,keepdims=True)
    # Keep the exact original weights anywhere a third region contributes,
    # even the few traces of the tail group below the upper cut.
    outside = np.setdiff1d(np.arange(w.shape[1]),groups)
    follow[np.any(w[np.ix_(v,outside)]!=0,axis=1)] = 0
    changed = v[follow>0]
    result = w.copy()
    result[changed] = 0
    result[np.ix_(changed,groups)] = field[follow>0]
    assert np.allclose(result.sum(1),1) and (result>0).sum(1).max()<=4
    assert np.array_equal(w[shared],result[shared])
    assert np.array_equal(w[:,outside],result[:,outside])
    print(case,np.any(w!=result,axis=1).sum(),np.abs(w-result).max(),flush=True)
    return result


if __name__ == '__main__':
    work = Path(sys.argv[1])
    data = np.load(work/'original.npz')
    for case in sys.argv[2:]:
        np.savez(work/(case+'.npz'),w=fit(data,case))
