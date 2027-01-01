"""Independent bends. Use the same units, BVH and shared-index rule as 3B."""
import csv
from pathlib import Path
import sys
import bpy
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'detailed_3b')]
from cloth import BODY, RIG, OBJECTS, REFERENCE, geometry, evaluated, views, tree, pairs, crossing


def setup():
    bpy.context.scene.frame_set(1)
    arm = views.arm = bpy.data.objects[RIG]
    arm.animation_data_clear()
    for n in OBJECTS:
        k = bpy.data.objects[n].data.shape_keys.key_blocks[REFERENCE]
        assert k.value == 0
        k.mute = True
    return bpy.data.objects[BODY], arm


def emit(stream, row):
    writer = csv.DictWriter(stream, fieldnames=row)
    if not stream.tell():
        writer.writeheader()
    writer.writerow(row)
    stream.flush()


def rays(p, tri, mat, a, label, stream):
    # All body surfaces in one tree. Cast towards a triangular grid over each
    # affected material-4 face, then a separate projected neighbourhood.
    scene = tree((p*.001).astype('f4').tolist(), tri)
    patch = p[np.unique(a, axis=0)]
    grid = [(i,j,8-i-j) for i in range(9) for j in range(9-i)]
    points = np.einsum('ij,fjk->fik', np.array(grid)/8, patch).reshape(-1,3)
    for angle in (0,-45,45,-75,75,-90,90,180):
        theta = np.radians(angle)
        d = np.array([np.sin(theta),-np.cos(theta),0])
        u = np.array([-d[1],d[0],0])
        def hit(pt):
            _,_,face,dist = scene.ray_cast(pt*.001+d, -d)
            return (mat[face], 1000*(1-dist)) if face is not None else (-1, -np.inf)
        first = [hit(v) for v in points]
        visible = sum(m == 4 for m,_ in first)
        nearest = min(depth for _,depth in first)
        n = near = outside = 0
        if label in ('L34','L7','R4') and abs(angle)<=45:
            # ROI in the image plane, 8 mm extra on every side.
            xs, zs = points@u, points[:,2]
            for x in np.arange(xs.min()-8,xs.max()+8,.5):
                for z in np.arange(zs.min()-8,zs.max()+8,.5):
                    m, _ = hit(x*u+np.array([0,0,z]))
                    n += 1
                    near += m == 4
                    outside += m == -1
        emit(stream, dict(pose=label, az=angle, face_rays=len(first), first4=visible,
                          min_cover_mm=round(nearest,4), roi_rays=n, roi4=near, miss=outside))


def endpoints(a,b):
    """Clip the three edges of each face to its partner, in double precision."""
    points=[]
    for f,g in ((a,b),(b,a)):
        n=np.cross(g[1]-g[0],g[2]-g[0])
        for start,end in zip(f,np.roll(f,1,axis=0)):
            den=(end-start)@n
            if abs(den)<1e-10:
                continue
            t=((g[0]-start)@n)/den
            if 0<=t<=1:
                x=start+t*(end-start)
                if min(np.cross(np.roll(g,-1,axis=0)-g,x-g)@n)>=-1e-8:
                    points.append(x)
    return points


def bends(work, tag):
    obj, _ = setup()
    tri, mat = geometry(obj)
    h, legs = [tri[mat==j] for j in (3,4)]
    seam = np.intersect1d(h,legs)
    assert len(seam)==1177
    folder = work/('bends'+tag)
    with (work/f'bends{tag}.csv').open('x', newline='') as output, (work/f'rays{tag}.csv').open('x',newline='') as stream:
        for r in csv.DictReader((folder/'index.csv').open()):
            label = r['pose']
            file = folder/(label+'.txt')
            if label in ('legL','legR'):
                assert file.read_bytes()==(work/('samples'+tag)/file.name).read_bytes()
            views.julia_pose(file)
            p = evaluated(obj)
            pts = (p*.001).astype('f4').tolist()
            skirt = tree(pts,h)
            other = tree(pts,legs)
            hits = pairs(other,skirt,legs,h)
            shared = len(other.overlap(skirt))-len(hits)
            a,b = legs[hits[:,0]],h[hits[:,1]]
            row = dict(**r,p43=len(a),shared_pairs_excluded=shared,
                       touched_seam=int((np.isin(a,seam).any(1)|np.isin(b,seam).any(1)).sum()),
                       nearest_seam_mm='',plane_mm='',x0='',y0='',z0='',x1='',y1='',z1='',
                       confirmed=0,cross_min_z='',cross_max_z='',cross_median_z='')
            if len(a):
                mid = p[a].mean(1)
                row.update(zip(('x0','y0','z0','x1','y1','z1'),np.r_[mid.min(0),mid.max(0)].round(3)))
                row['nearest_seam_mm'] = round(np.linalg.norm(p[np.unique(a),None]-p[seam],axis=2).min(),3)
                row['plane_mm'] = round(np.minimum(crossing(p[a],p[b]),crossing(p[b],p[a])).max(),4)
                lines=[endpoints(f,g) for f,g in zip(p[a],p[b])]
                row['confirmed']=sum(bool(seg) for seg in lines)
                z=[point[2] for seg in lines for point in seg]
                if z:
                    row.update(zip(('cross_min_z','cross_max_z','cross_median_z'),np.percentile(z,[0,100,50]).round(3)))
                rays(p,tri,mat,a,label,stream)
            emit(output,row)
            print(tag,label,len(a),flush=True)


if __name__=='__main__':
    work,tag=sys.argv[sys.argv.index('--')+1:]
    bends(Path(work),tag)
