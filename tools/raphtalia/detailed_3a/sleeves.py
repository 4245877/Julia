"""Offline fitting in Blender millimetres. No pose or animation inputs at runtime."""
from pathlib import Path
import sys

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'detailed_2b'))
from fit_cloth import graph, relax, pack, edges, SIDES, smooth, turn


def fit(data, source):
    """Use the original sleeve seams, including all trim. Never edit a shared vertex."""
    f, m = data['tri0'], data['mat0']
    ids, local = np.unique(f[m == 2].ravel(), return_inverse=True)
    fixed = np.isin(ids, f[m != 2])
    p, w = source['x'].copy(), source['w'].copy()
    x = p[ids]
    names, bones = list(source['names']), list(data['bones'])
    assert names == list(data['names0'])
    edge = edges(local.reshape(-1, 3))
    i, j = edge.T
    adj = graph(x, edge)
    length = np.linalg.norm(x[i]-x[j], axis=1)
    cloth = coo_matrix((length, (i, j)), shape=adj.shape).tocsr()
    X, Y, Z = x.T
    cuff = np.isin(ids, f[m == 0]) & (abs(X) > 100)
    distance = dijkstra(cloth, directed=False, indices=np.flatnonzero(cuff), min_only=True)
    field = w[ids].astype(float)
    pos = x.copy()

    # Fan load into the chest and clavicle along the surface, never across the gap.
    # Taper before the front seam. Do not change the tessellation of the neckline.
    side_panel = smooth((Y+60)/58)
    cap = (smooth((abs(X)-22)/50)*smooth((250-abs(X))/90)*smooth((135-abs(Y-14))/65)*side_panel
           * smooth((Z-1050)/110)*smooth((1380-Z)/85)*~fixed)
    columns = np.flatnonzero(field[cap > 0].max(0) > 0)
    field[:, columns] = relax(field[:, columns], adj, .71*cap, 8)

    # Two folds already pass through each other at rest on the right.
    # Identify their sides in the original sculpture, not by nearest point in bind.
    fold = (smooth((-X-25)/55)*smooth((240+X)/75)*smooth((130-abs(Y-10))/75)*side_panel
            * smooth((Z-1090)/105)*smooth((1360-Z)/88))
    h = data['art'][ids, 2]
    pos[:, 0] += fold*(23*smooth((1380-h)/83)-6*smooth((h-1320)/92))

    for side, sign, share, angle in zip(SIDES, (1, -1), (.43, .38), (13, 15)):
        rows = np.flatnonzero((sign*X > 0) & ~fixed)
        y, z, u = Y[rows], Z[rows], sign*X[rows]
        g = distance[rows]
        clavicle, upper, fore, upper_twist, half = [names.index(side[k]) for k in (0, 1, 2, 8, 9)]
        wrist, elbow = [data['rest'][bones.index(side[k]), :3, 3]*1000 for k in (3, 2)]
        r = x[rows]-wrist
        axis = wrist-elbow
        axis /= np.linalg.norm(axis)

        # Keep full rotation on the seam. Give neighbouring layers a common
        # radial falloff even when they lie far apart along the piping.
        along = r@axis
        radius = np.linalg.norm(r-along[:, None]*axis, axis=1)
        full = smooth((125-np.hypot(radius, .74*along))/100)
        band = smooth(g/15)*smooth((225-g)/86)
        shift = band*(field[rows, fore]*(1-full)-field[rows, half]*full)
        field[rows, fore] -= shift
        field[rows, half] += shift

        # Spread the torque over the entire depth of the loose panel.
        amount = smooth((y-8)/295)*smooth((1210-z)/140)
        shift = share*amount*field[rows, half]
        field[rows, half] -= shift
        # Avoid introducing two competing influences on the narrow cuff.
        # Hand over to the twist and clavicle only farther back on the panel.
        high = .25*smooth((y-90)/150)
        via_twist = smooth((y-90)/100)
        field[rows, upper_twist] += (via_twist-high)*shift
        field[rows, upper] += (1-via_twist)*shift
        field[rows, clavicle] += high*shift

        # Preserve the layer spacing by turning both faces, trim and ribbon together.
        guard = smooth((1210-z)/170)*smooth((u-80)/85)
        arm = w[np.ix_(ids[rows], [clavicle, upper, fore, upper_twist, half])]
        guard *= smooth(arm.sum(1)/.4)
        bend = guard*smooth((y-10)/190)
        pos[rows] += (r@turn(axis, sign*angle).T-r)*bend[:, None]
        pos[rows, 0] += sign*17*smooth((y-56)/170)*smooth((460-y)/235)*guard
        if sign == 1:
            pos[rows, 0] += 16*smooth((z-940)/87)*smooth((95-y)/100)*guard*smooth((266-u)/76)

    changed = (~fixed) & (abs(field-w[ids]).max(1) > 1.e-6)
    w[ids[changed]] = pack(field[changed])
    p[ids[~fixed]] = pos[~fixed]
    for a, b in [(p, source['x']), (w, source['w'])]:
        assert np.isfinite(a).all() and np.array_equal(a[ids[fixed]], b[ids[fixed]])
    assert (w >= 0).all() and (w > 0).sum(1).max() <= 4 and np.allclose(w.sum(1), 1)
    return dict(x=p, w=w)


if __name__ == '__main__':
    folder = Path(sys.argv[1])
    source = dict(np.load(folder/'source.npz'))
    result = fit(np.load(folder/'data.npz'), source)
    for k in result:
        dist = np.linalg.norm(result[k]-source[k], axis=1)
        print(k, 'changed', (dist > 0).sum(), 'max', dist.max())
    np.savez(folder/'fit.npz', **result)
