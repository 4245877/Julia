"""Offline garment fit for Detailed 2B. Positions in Blender axes, millimetres."""
from pathlib import Path
import sys

import numpy as np
from scipy.sparse import coo_matrix, diags
from scipy.sparse.csgraph import dijkstra
from scipy.sparse.linalg import splu

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'detailed_2a'))
from anatomy import PELVIS, SIDES, X, smooth, turn
from fit import edges, closest_rotation


def graph(x, pairs):
    i,j = pairs.T
    length = np.linalg.norm(x[i]-x[j],axis=1)
    adj = coo_matrix((1/np.maximum(.5,length), (i,j)), shape=(len(x),)*2).tocsr()
    adj = adj + adj.T
    return diags(1/np.maximum(1e-9,adj.sum(1).A1)) @ adj


def relax(field, adj, amount, iterations):
    values = field.copy()
    for _ in range(iterations):
        values += amount[:,None] * (adj @ values-values)
    return values


def pack(w):
    ids = np.argpartition(-w, 4, axis=1)[:,:4]
    compact = np.zeros_like(w)
    np.put_along_axis(compact, ids, np.take_along_axis(w, ids, axis=1), axis=1)
    compact[compact<1.e-5] = 0
    total = compact.sum(1)
    assert total.min() > .5
    return compact / total[:,None]


def arap(source, target, pairs, strength, steps=22):
    """Fit with local proper rotations. Soft pins keep the silhouette and hard pins fix seams."""
    i,j = pairs.T
    d = source[i]-source[j]
    weight = np.clip(6/np.maximum(.08,np.linalg.norm(d,axis=1)),.2,25)**1.05
    G = coo_matrix((np.tile([1.,-1.],len(i)),(np.repeat(np.arange(len(i)),2),
                   pairs.ravel())),shape=(len(i),len(source))).tocsr()
    D = G.T @ diags(weight)
    solve = splu((D@G + diags(strength)).tocsc()).solve
    neighborhood = abs(D)
    p = target
    for _ in range(steps):
        cov = neighborhood @ ((p[i]-p[j])[:,:,None]*d[:,None,:]).reshape(-1,9)
        rot = closest_rotation(cov.reshape(-1,3,3))
        aim = np.einsum('nij,nj->ni',.5*(rot[i]+rot[j]),d)
        p = solve(D@aim + strength[:,None]*target)
    return p


def sleeves(data, x, w):
    # Measured in the v9 and 2A frames. Distal cuff rotation in degrees.
    angle, drop, guide = -149, 3, 1.4
    taper, width = 7, 26
    loose = .94
    tri, mat = data['tri0'], data['mat0']
    names = list(data['names0'])
    art = data['art']
    ids, local = np.unique(tri[mat==2].ravel(),return_inverse=True)
    pairs = edges(local.reshape(-1,3))
    a,b = pairs.T
    adj = graph(art[ids], pairs)
    lengths = np.linalg.norm(art[ids[a]]-art[ids[b]],axis=1)
    mesh = coo_matrix((lengths, (a,b)), shape=adj.shape).tocsr()
    skin = np.isin(ids,tri[mat==0])
    bones = list(data['bones'])
    for side, sign, key in zip(SIDES, (1,-1), ('L','R')):
        seam = skin & (sign*x[ids,0]>100)
        g = dijkstra(mesh,indices=np.where(seam)[0],directed=False,min_only=True)
        p = x[ids].copy()
        wrist = data['rest'][bones.index(side[3]),:3,3]*1000
        elbow = data['rest'][bones.index(side[2]),:3,3]*1000
        mask = data['mask'+key][ids]
        axis = (wrist-elbow)/191
        depth = sign*(p[:,1]-wrist[1])
        # Do not let the mask bleed to the chest or across the wrist seam.
        influence = smooth((mask-.005)/.35) * smooth(g/36)
        influence = relax(influence[:,None], adj, np.full(len(p),.75), 9)[:,0]
        influence *= smooth(g/14)*smooth((550-g)/80)
        # The two cuffs have different seams. Anchor both on the hand side.
        if sign < 0:
            rot = data['delta'][bones.index(side[2]),:3,:3].T
            q = art[ids] - [0,-182,1502]
            distal = q @ (turn(axis,angle)@rot).T
            amount = smooth((depth-15)/168)
            distal += (distal @ (turn(X,drop)-np.eye(3)).T)*amount[:,None]
            follow = smooth((-art[ids,1]-74)/104)
            follow = np.maximum(follow,smooth((112-g)/70))
            follow = relax(follow[:,None],adj,np.full(len(p),.73),10)[:,0]
            # Orient the upper fold along the low sleeve. Leave room for the armhole.
            u,v,h = art[ids].T
            upper = np.column_stack([-163+.62*(u+144)+.37*(v+105),
                                     35-(h-1390)*.63, 1180+1.19*(v+105)-.28*(u+152)])
            top = p+(upper-p)*guide
            goal = top + (distal+wrist-top)*follow[:,None]
            goal[:,0] -= 17*smooth((1230-p[:,2])/155)*smooth(g/100)
            stiffness = .00003+.012*follow**6+.0012*(1-follow)**4
            # Rotate the short skin tube inside the cuff. Taper to zero
            # before the palm, keeping fingers and the wrist pivot intact.
            tube = np.unique(tri[mat==0])
            pos = x[tube]-wrist
            h = pos @ axis
            tube = tube[(x[tube,0]<-100)&(h<taper)]
            pos = x[tube]-wrist
            u = pos@axis
            theta = np.radians(angle)*smooth((taper-u)/(taper+width))
            r = pos - u[:,None]*axis
            x[tube] += (np.cos(theta)-1)[:,None]*r + np.sin(theta)[:,None]*np.cross(axis,r)
            inner = np.unique(tri[mat==0].ravel())
            inner_edges = edges(np.searchsorted(inner,tri[mat==0]))
            adj_skin = graph(art[inner],inner_edges)
            weight = np.isin(inner,tube)&~np.isin(inner,ids[seam])
            x[inner] = relax(x[inner],adj_skin,.55*weight,11)
            p[seam] = x[ids[seam]]
        else:
            hanging = smooth((depth-32)/160)*smooth((1230-p[:,2])/230)
            goal = p + ((p-wrist) @ (turn(X,-12)-np.eye(3)).T)*hanging[:,None]
            goal[:,0] += 65*smooth((1230-p[:,2])/200)*smooth(depth/140)
            goal[:,0] += 29*smooth((depth-110)/90)
            stiffness = .005+.013*smooth((1200-p[:,2])/180)
        amount = influence*smooth((g-32)/63) if sign>0 else smooth((mask-.001)/.25)*smooth(g/6)
        goal = p+(goal-p)*amount[:,None]
        active = (amount > .001)&~skin
        cut = pairs[active[a]|active[b]]
        rows, sub = np.unique(cut.ravel(),return_inverse=True)
        pins = np.where(active[rows], stiffness[rows]+(.6 if sign>0 else .004)*smooth((28-g[rows])/28), 1000.)
        fitted = arap(art[ids[rows]],goal[rows],sub.reshape(-1,2),pins,64 if sign<0 else 30)
        goal[rows] = fitted
        p[active] = goal[active]
        x[ids] = p
        # Axial rotation belongs to the wrist rim. The hanging cloth follows
        # the half-roll follower. Its upper corner also follows the upper arm.
        shoulder, upper, fore, ut, ft = [names.index(side[k]) for k in (0,1,2,8,9)]
        band = w[ids].astype(float)
        level = band[:,[shoulder,upper,fore,ut,ft]].sum(1)
        full = smooth((1240-p[:,2])/135)*smooth((g-32)/55)
        band *= (1-full[:,None])
        level += (1-level)*full
        down = smooth((1340-p[:,2])/144)
        along = (p-elbow) @ axis
        flex = smooth((along+83)/166)
        free = smooth((p[:,1]-5)/190)*smooth((1180-p[:,2])/150)
        flex = flex*(1-free) + free*loose
        flex = np.maximum(flex, smooth((85-g)/55))
        axial = smooth((97-g)/83)
        twist = smooth((1260-p[:,2])/190)
        attach = (1-.35*(1-down))
        band[:,shoulder] = level*(1-attach)
        band[:,ut] = level*attach*(1-flex)*(1-twist)
        band[:,upper] = level*attach*(1-flex)*twist
        band[:,ft] = level*attach*flex*(1-axial)
        band[:,fore] = level*attach*flex*axial
        affected = np.where(influence>.0001)[0]
        cols = np.flatnonzero(band[affected].max(0)>0)
        band[:,cols] = relax(band[:,cols],adj,.78*influence,19)
        w[ids] = pack(w[ids]+(band-w[ids])*influence[:,None])
        if sign < 0:
            # Former seam diffusion put the upper arm even on the short
            # exposed part of the forearm. Keep both lips moving together.
            close = np.unique(np.r_[ids[g<86],tube])
            rate = np.zeros(len(x))
            rate[ids] = smooth((86-g)/65)
            rate = rate[close]
            rate = np.maximum(rate,smooth(-((x[close]-wrist)@axis)/15)*np.isin(close,tube))
            w[close] *= (1-rate[:,None])
            w[close,fore] += rate
            w[close] = pack(w[close])


    # The back edge on the left is nearly flat in v9. A partial rigid fit
    # keeps the double layer from folding through itself in the corner.
    left = ids[(data['x0'][ids,0]>10)&(data['maskL'][ids]>.005)]
    rest = data['x0'][left]
    wrist = np.array([241.525,-23.277,916.953])
    fore = data['delta'][bones.index(SIDES[0][2]),:3,:3].T
    target = (art[left]-[454,195,1204]) @ (turn(X,-12)@fore).T+wrist
    target[:,0] += 94*smooth((rest[:,1]+15)/205)
    blend = smooth((rest[:,1]-55)/126)*smooth((1125-rest[:,2])/100)
    x[left] += .54*(target-x[left])*blend[:,None]

    # Fair both sides of a small folded seam together, after the larger fit.
    patch = np.flatnonzero(np.linalg.norm(art-[-23,-155,1501],axis=1)<6)
    falloff = smooth((6-np.linalg.norm(art[patch]-[-23,-155,1501],axis=1))/4)
    adjacent = graph(art,edges(tri[(mat==0)|(mat==2)]))[patch]
    for _ in range(3):
        x[patch] += .25*falloff[:,None]*(adjacent@x-x[patch])


def hair(data):
    back, left, right = [data['x'+k].copy() for k in '123']
    x,y,z = back.T
    back[:,1] += 49*smooth((1435-z)/164)*smooth((y+18)/94)
    x,y,z = left.T
    low = smooth((1400-z)/267)*smooth((y+85)/100)
    left[:,1] += 112*low
    left[:,0] -= 64*low
    x,y,z = right.T
    low = smooth((1350-z)/205)
    right[:,0] += 40*low
    right[:,1] -= 55*low
    return back,left,right


def tail(data, x):
    ids = np.unique(data['tri0'][data['mat0']==1])
    p = x[ids]
    a = smooth(np.maximum((-p[:,0]-102)/105,(p[:,1]-143)/97))*smooth((1110-p[:,2])/128)
    p[:,2] -= 63.96*a
    p[:,1] += 30.42*a
    x[ids] = p


def hakama(data, x, w):
    follow, width, shin, pinch, narrow = .89, 262, .94, 32., .66
    mat, tri = data['mat0'], data['tri0']
    ids = np.unique(tri[mat==3])
    names = list(data['names0'])
    q = x[ids].copy()
    u,v,h = q.T
    # Local room under the hands. Pin the thigh seam and waistband.
    side = smooth((abs(u)-76)/105)*smooth((1090-h)/114)
    high = smooth((h-np.where(u>0,779,831))/66)
    side *= high
    side *= 1 - (u<0)*smooth((v-55)/44)
    q[:,0] -= np.sign(u)*pinch*side
    # Separate two near-touching thigh folds in the original bind surface.
    for a,b in ((80,-68),(-92,57)):
        distance = np.linalg.norm(q-[a,b,733],axis=1)
        q[:,1] += np.sign(b)*2.8*smooth((32-distance)/22)
    x[ids] = q
    # Blend the two shins across the centre. Keep the nearby leg field
    # on the inner fold, with more pelvic support towards the back.
    radial = np.hypot(abs(u)-106,v+30)
    near = smooth((204-radial)/112)*smooth((abs(u)-26)/64)
    near *= 1-narrow*smooth((130-u)/80)*smooth((radial-60)/72)*smooth((696-h)/166)
    near *= 1-.75*smooth((abs(u)-155)/76)*smooth((712-h)/186)
    front = smooth((-v+90)/195)
    outer = smooth((radial-78)/115)
    blend = smooth((797-h)/168)*(1-near)
    blend += outer*smooth((816-h)/152)*(1-blend)*smooth((h-480)/200)
    strength = follow*(.40+.60*front)*smooth((886-h)/427)
    lower = smooth((822-h)/448)*shin
    field = np.zeros_like(w[ids])
    for i,side in enumerate(SIDES):
        ratio = (1-2*i)*u/width
        field[:,names.index(side[10])] = strength*smooth(2*ratio)*(1-lower)
        field[:,names.index(side[5])] = strength*smooth(.5+ratio)*lower
    field[:,names.index(PELVIS)] = 1-field.sum(1)
    result = w[ids] + (field-w[ids])*blend[:,None]
    for side in SIDES:
        a,b = [names.index(side[k]) for k in (10,4)]
        take = smooth((719-h)/118)*result[:,b]
        result[:,a] += take
        result[:,b] -= take
    w[ids] = pack(result)


def build(data):
    x,w = data['x0'].copy(),data['w0'].copy()
    sleeves(data,x,w)
    tail(data,x)
    hakama(data,x,w)
    # Keep the roots on the head. Let the lower back locks follow the chest.
    back = data['w1'].copy()
    assert data['names1'][0]=='spine_03.x_016'
    back[:,0] += .61*smooth((1425-data['x1'][:,2])/170)*(1-back[:,0])
    back[:,1] = 1-back[:,0]
    return dict(x0=x,w0=w,w1=back,**dict(zip(('x1','x2','x3'),hair(data))))


if __name__ == '__main__':
    np.savez(sys.argv[2], **build(np.load(sys.argv[1])))
