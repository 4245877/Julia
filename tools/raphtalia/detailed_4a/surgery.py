"""A/B trial restricted to the left thumb. IDs in the sorted 3B hand mask.
Two traces follow the existing valleys, no removal of source faces. The first
stops at the thenar web, the second loops around the bridge to the ring finger.
"""
import numpy as np
from scipy.sparse import csr_matrix, diags
from scipy.sparse.csgraph import dijkstra
from handmesh import Mesh, unit

PALM=[3215,3222,3224,3226,3334,3330,3338,3340,3346,3444,3455,3447,3453,3468,
      3471,3611,3615,3619,3629,3677,3681,3678,3680,3686,3915,3916,3920,3921,3923,3926,
      4170,4173,4230,4222,4227,4225,4174,4184,4183,4176,3941,3935,3944,3943,3878,3644,
      3643,3642,3588,3582,3437,3457,3438,3434,3433,3432,3429,3428,3439,3323,3318,3317,3313]
RING=[3866,3870,3874,3873,3875,3876,4124,4122,4123,4409,4397,4399,4401,4405,4407,4424,
      4402,4421,4422,4425,4163,4165,4162,4160,4159,3910,3908,3904,3902,3899,3868,3867]


def edges(f):
    return np.unique(np.sort(f[:,[[0,1],[1,2],[2,0]]].reshape(-1,2),axis=1),axis=0)


def adjacency(p,f):
    e=edges(f)
    g=csr_matrix((np.linalg.norm(p[e[:,0]]-p[e[:,1]],axis=1),e.T),shape=(len(p),)*2)
    return g+g.T


def normalized(g):
    return diags(1/g.sum(1).A1)@g


def split(mesh):
    x=mesh.x.tolist()
    raw=mesh.tri
    f=raw.copy()
    lut={(v,t[(i+1)%3]):(n,t[(i-1)%3]) for n,t in enumerate(raw) for i,v in enumerate(t)}
    assert len(lut)==raw.size
    def new(p):
        x.append(p)
        return len(x)-1
    def trace(ids,closed):
        other=[]
        for j,v in enumerate(ids):
            if not closed and j in (0,len(ids)-1):
                other.append(v)
                continue
            other.append(new(x[v]))
            a=ids[(j+1)%len(ids)]
            while a!=ids[j-1]:
                k,a=lut[v,a]
                f[k,raw[k]==v]=other[-1]
        return other
    palm=trace(PALM,False)
    ring=trace(RING,True)
    # Shared web at the base, interior strips traversed from opposite sides.
    extra=[]
    bridge=[new((1-u)*mesh.x[PALM[-1]]+u*mesh.x[PALM[0]]) for u in np.arange(1,9)/9]
    def cap(loop,rings):
        from scipy.spatial import Delaunay
        from scipy.sparse.linalg import spsolve
        # Fill a convex parameter domain, then extend the measured boundary harmonically.
        n=len(loop)
        theta=np.arange(n)*2*np.pi/n
        theta+=-np.pi/2 if n>40 else 0
        uv=np.stack((np.cos(theta),np.sin(theta)),axis=1)*([6,19] if n>40 else [6,6])
        r=18 if n>40 else 5
        grid=np.array([(u+.3*(v%2),v) for v in range(-r,r+1) for u in range(-5,6)])
        grid=grid[((grid/[4.6,r-1])**2).sum(1)<1]
        uv=np.vstack([uv,grid])
        t=Delaunay(uv).simplices
        g=normalized(adjacency(uv,t).sign())
        from scipy.sparse import eye
        xyz=spsolve(eye(len(grid),format='csr')-g[n:,n:],g[n:,:n]@np.array([x[i] for i in loop]))
        idx=loop+[new(v) for v in xyz]
        extra.extend(np.array(idx)[t].tolist())
    cap(PALM+bridge,3)
    cap((palm+bridge)[::-1],3)
    cap(RING,2)
    cap(ring[::-1],2)
    f=np.vstack([f,extra])
    directed=np.vstack([f[:,[i,(i+1)%3]] for i in range(3)])
    assert len(np.unique(directed,axis=0))==len(directed)
    assert len(np.unique(f))==len(x)
    # Fair the new opposing walls with fixed exterior and a narrow movable rim.
    p=np.array(x)
    g=adjacency(p,f)
    g.data[:]=1.
    avg=normalized(g)
    seam=np.r_[PALM,RING,np.arange(len(mesh.x),len(x))]
    weight=np.zeros(len(p))
    weight[np.unique(g[seam].indices)]=.45
    weight[seam]=1
    weight[np.linalg.norm(p-mesh.x[4226],axis=1)<3.4]=1
    for i in [3215,3313,3582]:
        weight=np.maximum(weight,np.clip((8-np.linalg.norm(p-mesh.x[i],axis=1))/4,0,1))
    weight[bridge]=.88
    start=p.copy()
    for _ in range(22):
        p+=.6*(weight[:,None]*(avg@p-p)+(1-weight[:,None])*(start-p))
    return p,f


def paint(mesh,x,f,cut):
    # Bone proximity seeds, diffused along the actual surface. No transmission
    # through the air gaps between distal segments. Keep the four strongest.
    p=mesh.local(x,0)
    h=mesh.local(mesh.heads[:15],0)
    v=mesh.local(mesh.ends[:15]-mesh.heads[:15]+mesh.heads[30],0)
    d=p[:,None]-h
    t=np.clip((d*v).sum(2)/(v*v).sum(1),0,1)
    dist=((d-t[:,:,None]*v)**2).sum(2)
    g=adjacency(p,f)
    avg=g.copy()
    avg.data=1/np.maximum(avg.data,1.)
    avg=normalized(avg)
    y=p[:,1]
    palm=np.exp(-np.maximum(0,y-53)**2/96.)
    score=np.exp(-dist/38.)
    score[:,0]*=1.5
    w=np.column_stack((score,palm))
    w/=np.maximum(w.sum(1,keepdims=True),1.e-25)
    if cut:
        # Paths to unambiguous pads remain on the correct side of each new wall.
        seeds=[np.argmax((p[:,2]+p[:,1])*(p[:,0]>-12)*(p[:,0]<6)*(p[:,1]<100)*(p[:,2]>20)*(x[:,0]>0)),
               5141,5219,4495,3777]
        geo=dijkstra(g,indices=seeds).T
        active=(x[:,0]>0)&(y>40)
        thumb=(geo[:,0]<36)&active
        w[thumb,3:]=0
        w[(geo[:,0]>48)&(y>53),:3]=0
        for digit in range(1,5):
            on=(geo[:,digit]<35)&active
            w[on,:3*digit]=0
            w[on,3*digit+3:]=0
        w/=np.maximum(w.sum(1,keepdims=True),1.e-25)
    for _ in range(10):
        w+=.6*(avg@w-w)
    if cut:
        from scipy.sparse.linalg import spsolve
        # Broader fairing at the base of the thenar eminence.
        area=np.linalg.norm(np.cross(p[f[:,1]]-p[f[:,0]],p[f[:,2]]-p[f[:,0]]),axis=1)/6
        mass=np.bincount(f.ravel(),weights=np.repeat(area,3))
        lap=diags(g.sign().sum(1).A1)-g.sign()
        radius=1.+7.*np.clip((geo[:,0]-19)/16,0,1)*np.clip((66-geo[:,0])/12,0,1)
        prior=diags(mass/(radius*radius))
        w=spsolve(lap*.24+prior,prior@spsolve(lap*.24+prior,prior@w))
    out=np.zeros((len(p),32))
    out[:len(mesh.x)]=mesh.w
    mix=np.clip((y-21)/20,0,1)*(x[:,0]>0)
    mix[:len(mesh.x)][mesh.w.sum(1)<.9999995]=0
    changed=mix>0
    out*=1-mix[:,None]
    out[:,list(range(15))+[30]]+=mix[:,None]*w
    val=out[changed]
    np.put_along_axis(val,np.argsort(-val)[:,4:],0,axis=1)
    val[val<.002]=0
    assert np.min(val.sum(1))>.1
    out[changed]=val/val.sum(1,keepdims=True)
    return out.astype('f4')


def clearance(mesh,data):
    """Give the two new inner surfaces room to move even from the sculpted Bind.
    Distances and offsets are in mm. Only edit the static rest coordinates.
    """
    from scipy.sparse.linalg import spsolve
    x,f,w=data['x'],data['tri'],data['w']
    g=adjacency(x,f)
    p=mesh.local(x,0)
    thumb=w[:,:3].sum(1)
    ids=np.arange(len(mesh.x),len(x))
    ring=np.r_[RING,ids[(p[ids,0]<-9)&(p[ids,2]>15)]]
    d=dijkstra(g,indices=ids,min_only=True)
    r=dijkstra(g,indices=ring,min_only=True)
    def smooth(v):
        y=np.clip(v,0,1)
        return y*y*(3-2*y)
    radial=smooth(1-r/10)*(.5*thumb-.8*(1-thumb))
    palmar=smooth(1-d/10)*(2*thumb-(1-thumb))
    delta=np.stack((radial,np.zeros(len(x)),palmar),axis=1)
    delta*=smooth((p[:,1]-38)/37)[:,None]
    a,b,c=x[f].transpose(1,0,2)
    mass=np.bincount(f.ravel(),weights=np.repeat(np.linalg.norm(np.cross(b-a,c-a),axis=1)/6,3))
    lap=diags(g.sign().sum(1).A1)-g.sign()
    prior=diags(mass/3)
    delta=spsolve(lap*.36+prior,prior@delta)
    delta[d>13]=0
    delta[np.linalg.norm(delta,axis=1)<.02]=0
    # Fair the small rim between the middle and ring bases.
    u=x+delta@mesh.b[0].T
    rim=.28*smooth((5.-np.linalg.norm(x-x[4217],axis=1))/3)
    u+=rim[:,None]*(normalized(g.sign())@u-u)
    assert np.array_equal(u[x[:,0]<0],x[x[:,0]<0])
    return dict(data,x=u)


def design(path,cut):
    mesh=Mesh(path)
    x,f=split(mesh) if cut else (mesh.x,mesh.tri)
    w=paint(mesh,x,f,cut)
    return dict(x=x,w=w,tri=f,ids=mesh.ids,names=mesh.names,heads=mesh.heads,ends=mesh.ends)
