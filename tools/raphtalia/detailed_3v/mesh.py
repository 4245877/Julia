"""Evaluate posed surfaces in Blender. All masks are frozen in bind or author space."""
import csv
import sys
from pathlib import Path
import bpy
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from contacts import setup, tree, pairs, crossing, emit, views, evaluated, geometry
from frames import paths, primary
from cloth import Survey, areas, inset
from prepare import HAIR, scene
from dense import vertex_gap
from arms import clearance


def group_tree(q,f):
    ids, inverse=np.unique(f.ravel(),return_inverse=True)
    return tree(q[ids].tolist(),inverse.reshape(-1,3))


class Mesh(Survey):
    def __init__(self,work,obj,arm):
        super().__init__(work,obj)
        self.arm=arm
        self.obj=obj
        self.body=arm.pose.bones['root.x_01']
        self.shin=np.setdiff1d(self.groups[4],self.v)
        x=self.x
        self.thigh=[self.shin[(x[self.shin,0]*sign>0)&(x[self.shin,2]>=540)&(x[self.shin,2]<680)]
                    for sign in (1,-1)]
        self.hair=[(bpy.data.objects[n],geometry(bpy.data.objects[n])[0]) for n in HAIR]
        data=np.load(work/'data.npz')
        tri,mat=geometry(obj)
        assert np.array_equal(tri,data['tri0']) and np.array_equal(mat,data['mat0'])
        art=data['art']
        material=np.zeros(len(x),int)
        for i in [3,2,1,4,0]:
            material[self.groups[i]]=i
        k=self.groups[2]
        self.masks=[(data['mask'+s][k].mean(1)>.5)&(material[k]==2).all(1) for s in 'LR']
        assert [m.sum() for m in self.masks]==[17690,20038]
        self.sleeves=[np.unique(k[m]) for m in self.masks]
        self.tips=[v[art[v,2]<z] for v,z in zip(self.sleeves,(845,1180))]
        self.basek=areas(x,k)
        self.zones={'center':abs(self.ref[:,0])<75,'rear':self.ref[:,1]>60,'flank':abs(self.ref[:,0])>200}
        views.julia_pose(work/'samplesA/bind.txt')
        self.zero=evaluated(obj)
        self.local0=self.local(self.zero)

    def local(self,p):
        # Undo the pelvis pose in the bind world axes. Local Y of this bone
        # points up, local Z would instead measure a horizontal displacement.
        m=np.array(self.body.matrix)@np.linalg.inv(np.array(self.body.bone.matrix_local))
        return (p-m[:3,3]*1000)@np.linalg.inv(m[:3,:3]).T

    def measure(self,path,full,edges):
        views.julia_pose(path)
        p=evaluated(self.obj)
        q=(p*.001).astype('f4')
        x=self.x
        local=self.local(p)
        skirt=tree(q[self.v].tolist(),np.searchsorted(self.v,self.h))
        zmin,zmax=q[self.v,2].min(),q[self.v,2].max()
        row={}
        for i in [4,0,2,3]:
            f=self.groups[i]
            if i!=3:
                z=q[f,2]
                f=f[(z.min(1)<=zmax)&(z.max(1)>=zmin)]
            hits=pairs(skirt if i==3 else group_tree(q,f),skirt,f,self.h)
            a,b=f[hits[:,0]],self.h[hits[:,1]]
            key=f'p{i}3'
            row[key]=len(hits)
            side=x[a,0].mean(1)>0
            row[key+'L']=int(side.sum())
            row[key+'R']=int((~side).sum())
            if i in (0,2):
                for left,s in [(True,'L'),(False,'R')]:
                    val=0
                    if (side==left).any():
                        ids=np.unique(self.groups[i])
                        ids=ids[(x[ids,0]>0)==left]
                        val=inset(p,skirt,ids)
                    row[key+s+'_mm']=val
            if i==3:
                depth=np.minimum(crossing(p[a],p[b]),crossing(p[b],p[a]))
                row['plane33_mm']=round(float(depth.max(initial=0)),4)
                row['p33rear']=int((x[a,1].mean(1)>60).sum())
                row['p33center']=int((abs(x[a,0].mean(1))<75).sum())
                row['rear_plane_mm']=round(float(depth[x[a,1].mean(1)>60].max(initial=0)),4)
        ratio=areas(p,self.h)/np.maximum(self.base,1e-4)
        valid=self.base>1e-4
        row['expand']=int(((ratio>1.5)&valid).sum())
        row['shrink']=int(((ratio<.5)&valid).sum())
        for name,zone in self.zones.items():
            row['a50_'+name]=int((zone&valid&(abs(ratio-1)>.5)).sum())
        row['width_mm']=round(float(np.ptp(p[self.v,0])),4)
        for ids,name in [(self.rear,'rear'),(self.rim,'rim')]:
            row[name+'_world']=round(float((p[ids,2]-self.zero[ids,2]).max()),4)
            row[name+'_pelvis']=round(float((local[ids,2]-self.local0[ids,2]).max()),4)
        for j,(sign,s) in enumerate([(1,'L'),(-1,'R')]):
            row['thigh'+s]=vertex_gap(skirt,q[self.thigh[j]],zmax)
            row['sleeve'+s]=vertex_gap(skirt,q[self.sleeves[j]],zmax)
            for lo,hi,name in [(45,160,'inner'),(160,500,'outer')]:
                ids=self.rim[(x[self.rim,0]*sign>lo)&(x[self.rim,0]*sign<=hi)]
                row[name+s]=round(float(np.linalg.norm(local[ids]-self.local0[ids],axis=1).mean()),4)
            tip=p[self.tips[j]].mean(0)
            hand=self.arm.pose.bones[scene.SIDES[j][3]]
            row['ribbon'+s]=round(float(tip[2]-hand.head.z*1000),4)
            for axis,val in zip('xyz',tip):
                row['tip'+s+axis]=round(float(val),5)
        k=self.groups[2]
        for key in ('p22','hair','a50_L','a50_R','gapR_edges'):
            row[key]=''
        if full:
            kimono=tree(q.tolist(),k)
            row['p22']=len(pairs(kimono,kimono,k,k))
            row['hair']=sum(len(kimono.overlap(tree((evaluated(o)*.001).astype('f4').tolist(),f))) for o,f in self.hair)
            r=areas(p,k)/np.maximum(self.basek,1e-4)
            for s,m in zip('LR',self.masks):
                row['a50_'+s]=int((m&(self.basek>1e-4)&(abs(r-1)>.5)).sum())
        if edges:
            row['gapR_edges']=clearance(p,k[self.masks[1]],self.h)['gap_mm']
        return row

def inputs(work,tag,series,stage):
    if series=='control':
        for group,names in [('samples','bind legL legR idle ready resumed relaxed shiftL forward75 lateral elbows reach wrist'),
                            ('motion','mix_relaxed_legR'),('reach','r66_163 r66_164 r66_165 r68_0 r75_151')]:
            for name in names.split():
                yield name,work/(group+tag)/(name+'.txt'),True,name.startswith('r66_')
        return
    ticks=primary(series)
    if stage=='extra':
        ticks=[int(r['tick']) for r in csv.DictReader((work/'extra.csv').open()) if r['series']==series]
    for tick in ticks:
        u=min(tick,1968-tick)
        edges=series=='armR' and u in (670,671,672,673,674,960)
        full=series.startswith(('arm','wrist')) or u in (0,480,672,960)
        yield str(tick),work/(paths(series)+tag)/f'{series}_{tick}.txt',full,edges


def main(work,tag,stage,*groups):
    obj,arm=setup()
    mesh=Mesh(work,obj,arm)
    for name in groups:
        cache={}
        with (work/f'{stage}_{name}_{tag}.csv').open('x',newline='') as stream:
            for tick,path,full,edges in inputs(work,tag,name,stage):
                key=(path.read_bytes(),full,edges)
                if key not in cache:
                    cache[key]=mesh.measure(path,full,edges)
                r=cache[key]
                emit(stream,dict(series=name,t=tick,**r))
                print(tag,name,tick,*[r[k] for k in ('p43','p03','p23','p33','thighL','thighR','sleeveR','hair')],flush=True)


if __name__=='__main__':
    work,*args=sys.argv[sys.argv.index('--')+1:]
    main(Path(work),*args)
