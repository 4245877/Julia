"""Fit one static skin, using several empty-hand rotations. No animated corrections."""
from pathlib import Path
import sys
import numpy as np
from scipy.optimize import minimize
from surgery import design, edges, clearance, Mesh


def fit(data,path,poses):
    x,w,f=data['x'],data['w'].astype(float),data['tri']
    # Active weights are restricted to the original four slots from the local paint.
    active=(x[:,0]>0)&((w>0).sum(1)>1)&(w.sum(1)>.9999995)&(w[:,:15].sum(1)>0)
    ids=np.where(active)[0]
    e=edges(f)
    i,j=e[active[e].any(1)].T
    pos=x[:,[0,2,1]]*[1,1,-1]
    p0=np.ones((len(pos),4))
    p0[:,:3]=pos
    p0[:,3]=1000
    b=np.argsort(-w)[:,:4]
    seed=np.take_along_axis(w,b,axis=1)
    matrices=[]
    for pose in poses:
        table={s.split()[0]:np.array(s.split()[1:],float).reshape(4,4) for s in (path/(pose+'.txt')).read_text().splitlines()}
        matrices.append([table[n][:3,:] for n in data['names']])
    transforms=np.array(matrices)
    mid=(p0[i]+p0[j])*.5
    def jac(k):
        return np.einsum('pnkij,nj->npki',transforms[:,b[k]],mid)-mid[:,None,None,:3]
    left,right=jac(i),jac(j)
    unit=np.linalg.norm(pos[i]-pos[j],axis=1)
    length=unit[:,None]
    stiffness=1/length.clip(.6,3)
    full=seed.copy()
    free=(seed[ids]>0)
    a=seed[ids].copy()
    def energy(u):
        a[free]=u
        den=a.sum(1,keepdims=True).clip(1.e-6)
        full[ids]=a/den
        diff=np.einsum('npki,nk->npi',left,full[i])-np.einsum('npki,nk->npi',right,full[j])
        force=diff*stiffness[:,:,None]**2
        cost=(diff*force).sum()
        grad=np.zeros_like(full)
        np.add.at(grad,i,np.einsum('npki,npi->nk',left,force))
        np.add.at(grad,j,-np.einsum('npki,npi->nk',right,force))
        err=full-seed
        cost+=20*(err**2).sum()
        result=(grad+20*err)[ids]
        result=(result-(full[ids]*result).sum(1,keepdims=True))/den
        return .5*cost,result[free]
    res=minimize(energy,a[free],jac=True,method='L-BFGS-B',bounds=[(.0001,1)]*free.sum(),
                 options={'maxiter':90,'maxcor':8})
    print('Static weight objective',res.nit,res.fun,flush=True)
    energy(res.x)
    out=full[ids].copy()
    out[out<.001]=0
    out/=out.sum(1,keepdims=True)
    w[ids]=0
    w[ids[:,None],b[ids]]=out
    data['w']=w.astype('f4')
    return data


if __name__=='__main__':
    path=Path(sys.argv[1])
    for tag in ['paint','split']:
        data=design(path,tag=='split')
        data=fit(data,path,sys.argv[2:] or ['rest','open','partial','oppose'])
        if tag=='split':
            np.savez(path/'tight-data.npz',**data)
            data=clearance(Mesh(path),data)
        np.savez(path/(tag+'-data.npz'),**data)
