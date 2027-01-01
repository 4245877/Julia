"""Offline surface fit for the v9 sculpture. Run with system Python (SciPy)."""
import sys
import numpy as np
from scipy.sparse import coo_matrix, diags
from scipy.sparse.linalg import splu
from anatomy import Rig, SIDES, CHEST, X, turn, smooth
from skin import body_weights, inverse_skin


def edges(tri):
    return np.unique(np.sort(np.vstack([tri[:,[0,1]],tri[:,[1,2]],tri[:,[2,0]]]),axis=1),axis=0)


def diffuse(weights, p, E, material):
    """Only diffuse along connected edges. Two touching surfaces need not move together."""
    a,b = E.T
    v = np.clip(6 / np.maximum(.25,np.linalg.norm(p[a]-p[b],axis=1)), .3, 10.)
    A = coo_matrix((v,(a,b)),shape=(len(p),)*2).tocsr()
    A += A.T
    A = diags(1/np.asarray(A.sum(1)).ravel())@A
    band = np.where(material[a]!=material[b])[0]
    seam = np.zeros(len(p))
    seam[E[band]] = 1
    for _ in range(9):
        seam = np.maximum(seam,np.minimum(1,2*(A@seam)))
    mask = np.maximum(seam, .65*(material==2))
    mask[(material==0)&(p[:,2]>1100)] *= .3
    # Preserve the common analytic thigh/cloth field where the upper leg and
    # outer fold almost touch. Smooth the shared centre seam independently.
    outer = smooth((abs(p[:,0]-30)-75)/50)*smooth((p[:,2]-585)/69)*(1-smooth((p[:,2]-826)/80))
    for n,x in weights.items():
        if n.startswith('c_') and 'tail' not in n:
            continue
        before = x.copy()
        for _ in range(14):
            x += mask*(A@x-x)
        x += outer*(before-x)


def closest_rotation(m):
    u,_,vt = np.linalg.svd(m)
    u[:,:,2] *= np.linalg.det(u@vt)[:,None]
    return u@vt


def sleeve_fit(rig,p,E,material,old,raw,linear):
    """Fit the folded right sleeve with local rigid rotations and a sparse edge solve.
    Large relative angles in the sculpture make direct inverse skinning unstable.
    Only the bind surface changes. A reference corrective in Blender restores the sculpture.
    """
    out, normals = raw.copy(),linear.copy()
    suffix = '.R'
    a,e,w = rig.hands[1]
    mask = sum(old[name+suffix] for name in ('clavicle','upper_arm','forearm','hand'))
    active = ((mask>.002)&(material==2)) | ((material==0)&(abs(p[:,0]-w[0])<100))
    ids = np.unique(E[active[E].any(1)])
    sub = np.full(len(p),-1)
    sub[ids] = np.arange(len(ids))
    i,j = sub[E[active[E].any(1)]].T
    q = p[ids]
    u = (q-a)@(e-a)/213**2
    f = (q-e)@(w-e)/191**2
    # Preserve the opening, cord and long cuff together. The fabric can roll
    # independently of the hand during this fit, without introducing a joint.
    fore = SIDES[1][2]
    ref = rig.skin()[fore]
    r = ref[:3,:3]@turn(rig.bind[fore][:3,1],-50)@turn(X,-37)
    cuff = (q-w)@r + rig.bind[SIDES[1][3]][:3,3]
    upper = (q-a)@rig.skin()[SIDES[1][1]][:3,:3]+rig.bind[SIDES[1][1]][:3,3]
    torso = (q-rig.skin()[CHEST][:3,3])@rig.skin()[CHEST][:3,:3]
    t = smooth((old['forearm'+suffix][ids]-.04)/.87)
    t = np.maximum(t, smooth((f-.45)/.34)*smooth((-q[:,1]-120)/46))
    arm = upper*smooth((u+.14)/.45)[:,None]+torso*(1-smooth((u+.14)/.45))[:,None]
    goal = arm+(cuff-arm)*t[:,None]
    pins = (~active[ids])|(material[ids]==0)
    goal[pins] = raw[ids[pins]]
    strength = .000045 + .0008*(t**6 + (1-smooth((u-.02)/.35))*(1-t)**6)
    strength[pins] = 1000
    d = q[i]-q[j]
    k = np.clip(6 / np.maximum(np.linalg.norm(d,axis=1),.08),.2,25)**1.05
    D = coo_matrix((np.r_[k,-k],(np.r_[i,j],np.tile(np.arange(len(i)),2))),
                   shape=(len(q),len(i))).tocsr()
    G = coo_matrix((np.tile([1.,-1.],len(i)),(np.repeat(np.arange(len(i)),2),
                   np.column_stack([i,j]).ravel())),shape=(len(i),len(q))).tocsr()
    solve = splu((D@G+diags(strength)).tocsc()).solve
    neighborhood = abs(D)
    now = goal
    for _ in range(48):
        cov = (neighborhood@((now[i]-now[j])[:,:,None]*d[:,None,:]).reshape(-1,9)).reshape(-1,3,3)
        rot = closest_rotation(cov)
        target = np.einsum('nij,nj->ni',.5*(rot[i]+rot[j]),d)
        now = solve(D@target + strength[:,None]*goal)
    change = ~pins
    out[ids[change]] = now[change]
    normals[ids[change]] = rot[change].transpose(0,2,1)
    return out,normals


def fit(rig,p,tri,material,old):
    kimono = material==2
    W = body_weights(rig,p,old,material)
    E = edges(tri)
    diffuse(W,p,E,material)
    raw,M,keys,ids,w = inverse_skin(rig,p,W)
    bind,normals = sleeve_fit(rig,p,E,material,old,raw,M)
    # Fix the measurement mask before comparing inverse skinning and the elbow fit.
    for suffix in ('.L','.R'):
        mask = sum(old[n+suffix] for n in ('clavicle','upper_arm','forearm'))
        faces = tri[(mask[tri].mean(1)>.5) & kimono[tri].all(1)]
        def areas(vertices):
            a,b,c = vertices[faces].transpose(1,0,2)
            return np.linalg.norm(np.cross(b-a,c-a),axis=1)
        original = areas(p)
        for name,v in [('inverse',raw),('bind',bind)]:
            area = areas(v)
            bad = np.count_nonzero(abs(area/np.maximum(1.e-9,original)-1)>.5)
            print('Sleeve',suffix,name,len(faces),'area50',bad,'ratio',area.sum()/original.sum())
    return dict(bind=bind, normals=normals, correction=raw-bind, keys=keys, ids=ids, w=w)


if __name__ == '__main__':
    data = np.load(sys.argv[1])
    result = fit(Rig(data['eyes']),data['p'],data['tri'],data['material'],
                 dict(zip(data['names'],data['weights'])))
    np.savez(sys.argv[2],**result)
