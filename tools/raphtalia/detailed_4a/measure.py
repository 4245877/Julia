"""Details in mm. The skin markers are frozen vertex patches, not IK targets."""
import csv
from pathlib import Path
import sys
import numpy as np
from scipy.sparse.csgraph import dijkstra
from handmesh import Mesh, unit
from surgery import adjacency, edges

POSES=['bind','oldRest','oldOpen','oldOpp','rest','open','partial','oppose']


def table(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def write(path,rows):
    with path.open('w',newline='',encoding='utf8') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        for row in rows:
            writer.writerow({k:round(float(v),6) if isinstance(v,(float,np.floating)) else v for k,v in row.items()})


def areas(p,t):
    a,b,c=p[t].transpose(1,0,2)
    return np.linalg.norm(np.cross(b-a,c-a),axis=1)*.5


def angle(a,b):
    return np.degrees(np.arccos(np.clip(unit(a)@unit(b),-1,1)))


def patches(m,s):
    p=m.local(m.x,s)
    result=[]
    for j in range(5):
        k=15*s+3*j+2
        a,b=m.local(m.heads[k],s),m.local(m.ends[k],s)
        d=unit(b-a)
        if not j:
            n=np.array([-.25,.65,-.8] if s else [-.1,.4,-.95])
        else:
            proximal=unit(m.local(m.heads[k-1],s)-m.local(m.heads[k-2],s))
            n=np.cross(np.cross(proximal,[0,0,1]),d)
        n=unit(n-d*(d@n))
        u=(p-a)@d
        reg=np.where((m.w[:,k]>.55)&(u>5))[0]
        if len(reg)<20:
            reg=np.where((m.w[:,k]>.34)&(u>5))[0]
        assert len(reg)>=12
        center=a+d*(18 if j==0 else min(13,np.linalg.norm(b-a)*.6))
        off=(p[reg]-center).mean(0)
        center+=off-d*(d@off)
        def nearest(axis):
            dist=np.linalg.norm(p[reg]-center-axis*6,axis=1)
            return reg[dist.argsort()[:min(12,len(reg)//3)]]
        result.append([nearest(n),nearest(-n),reg[u[reg].argsort()[-12:]]])
    return result


def axis_angle(a,b):
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b)),np.dot(a,b)))


def joint_data(path):
    rows={}
    for r in table(path/'bones.csv'):
        rows.setdefault((r['pose'],r['side']),[]).append([float(x) for x in list(r.values())[3:]])
    return {k:np.array(v) for k,v in rows.items()}


def flexions(b):
    # Signed flexion reconstructed from positions, independently of HandPose.
    v=unit(np.vstack([b[1,:3]-b[0,:3],b[2,:3]-b[1,:3],b[2,3:6]]))
    n=unit(np.cross(v[0],[0,0,1]))
    def bend(u,w):
        u,w=unit(u-n*(u@n)),unit(w-n*(w@n))
        return np.degrees(np.arctan2(np.cross(u,w)@n,u@w))
    return [np.degrees(np.arcsin(v[0,2])),np.degrees(np.arctan2(v[0,0],v[0,1])),bend(v[0],v[1]),bend(v[1],v[2])]


def metrics(path,tag,report):
    m=Mesh(path)
    bones=joint_data(path)
    cpu={(r['pose'],r['side']):r for r in table(path/'cpu.csv')}
    blender={r['pose']:r for r in table(path/'blender.csv')}
    x=m.pose('bind')
    g=adjacency(x,m.tri)
    edge=edges(m.tri)
    rows,controls,links,isolated,compare=[],[],[],[],[]
    for key,r in blender.items():
        delta=np.linalg.norm(m.pose(key)-np.load(path/(key+'.npz'))['x'],axis=1)
        compare.append(dict(pose=key,n=len(x),max_mm=delta.max(),mean_mm=delta.mean()))
    write(path/'agreement.csv',compare)
    print(tag,'Julia-Blender max mm',max(r['max_mm'] for r in compare))
    for s,side in enumerate('LR'):
        sel=m.side==s
        f=m.tri[sel[m.tri[:,0]]]
        e=edge[sel[edge[:,0]]]
        patch=patches(m,s)
        def points(name):
            p=m.hand(name,s)
            return np.array([[p[k].mean(0) for k in digit] for digit in patch])
        tip_ids=[z[2] for z in patch]
        tip=points('bind')[:,2]
        for i,j in [(0,3),(0,1),(1,2),(2,3),(3,4)]:
            r=dijkstra(g,indices=tip_ids[i],min_only=True)[tip_ids[j]]
            links.append(dict(model=tag,side=side,a='TIMRP'[i],b='TIMRP'[j],
                              straight_mm=np.linalg.norm(tip[i]-tip[j]),shortest_edge_path_mm=r.min(),
                              shared05=int(((m.w[:,s*15+i*3:s*15+i*3+3].sum(1)>.05)&
                                            (m.w[:,s*15+j*3:s*15+j*3+3].sum(1)>.05)).sum())))
        # A fixed seam mask for the given resource, declared before evaluation.
        region=m.w[:,s*15:s*15+15].reshape(len(m.x),5,3).sum(2)
        web=(region>.05).sum(1)>1
        seam=web[e].any(1)
        def lengths(q):
            return np.linalg.norm(q[e[:,0]]-q[e[:,1]],axis=1)
        for name in POSES:
            p=m.pose(name)
            b=bones[name,side]
            raw=cpu[name,side]
            bl=blender[name]
            pt=points(name)
            T,I=pt[:2]
            norm=unit(T[0]-T[1])
            ratio=areas(p,f)/areas(x,f)
            stretch=lengths(p)/lengths(x)
            rows.append(dict(model=tag,pose=name,side=side,majority=raw['majority'],strict=raw['strict'],
                             folds=raw['folds'],self=bl['self'+side],p03=int(bl['p03L']) if s==0 else int(bl['p03'])-int(bl['p03L']),
                             areaMin=ratio.min(),areaMax=ratio.max(),area50=int((abs(ratio-1)>.5).sum()),
                             area50pct=100*(abs(ratio-1)>.5).mean(),web99=np.percentile(stretch[seam],99),
                             webMax=stretch[seam].max(),maxEdge=stretch.max(),pads_mm=np.linalg.norm(I[0]-T[0]),
                             aim=norm@unit(I[0]-T[0]),facing=norm@unit(I[1]-I[0]),nailRadial=-norm[0],nailDistal=-norm[1],
                             nailPalmar=-norm[2],fan_mm=np.linalg.norm(pt[1,2]-pt[-1,2])))
            for j in range(5):
                start=((j+4)%5)*3
                joints=b[start:start+3]
                a,spread,mid,end=flexions(joints)
                v=unit(pt[j,2]-joints[-1,:3])
                controls.append(dict(model=tag,side=side,pose=name,digit='TIMRP'[j],
                    base=a,spread=spread,mid=mid,end=end,
                    mid3D=axis_angle(joints[0,3:6],joints[1,3:6]),end3D=axis_angle(joints[1,3:6],joints[2,3:6]),
                    radial=pt[j,2,0],distal=pt[j,2,1],palmar=pt[j,2,2],
                    tip_radial=v[0],tip_distal=v[1],tip_palmar=v[2],tip_axis_error_deg=angle(v,joints[2,3:6])))
        for group,ref in [('joint','bind'),('free','rest')]:
            for k in range(21):
                key=group+side+str(k)
                if key not in blender:
                    continue
                j=k//4+1 if k<16 else 0
                before=points(ref)
                movement=points(key)-before
                delta=movement[j,2]
                other=np.linalg.norm(movement[:,2],axis=1)
                other[j]=-1
                op=before[j,0]-before[j,1]
                normals=unit(op+movement[j,0]-movement[j,1])
                isolated.append(dict(start=ref,pose=key,side=side,digit='TIMRP'[j],
                    motion=(['MCP','spread','PIP','DIP'][k%4] if j else ['CMC-palmar','CMC-radial','pronation','MCP','IP'][k-16]),
                    turn_deg=4,tip_mm=np.linalg.norm(delta),radial=delta[0],distal=delta[1],palmar=delta[2],
                    along_pad=delta@unit(op),pad_rotation_deg=angle(op,normals),other='TIMRP'[other.argmax()],
                    other_tip_mm=other.max(),self=blender[key]['self'+side],majority=cpu[key,side]['majority']))
    for key,items in [('summary',rows),('angles',controls),('bridges',links),('isolated',isolated)]:
        report.setdefault(key,[]).extend(items)


if __name__=='__main__':
    work=Path(sys.argv[1])
    report={}
    for folder,tag in zip(sys.argv[2:],'BWA'):
        metrics(work/folder,tag,report)
    for k,rows in report.items():
        if rows:
            write(work/(k+'.csv'),rows)
