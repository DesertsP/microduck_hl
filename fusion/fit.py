"""Offline ridge fit. Runtime is a weighted sum of local linear feedback laws."""
from .collect import out,np,time
from impulse.local import region
import os,sys
def backend():
    from pathlib import Path
    root=Path('local/gpufit').resolve()
    sys.path.append(str(root))
    paths=[str(p) for p in (root/'nvidia').glob('*/bin')]
    os.environ['PATH']=os.pathsep.join(paths+[os.environ['PATH']])
    os.environ['CUDA_PATH']=str(root/'nvidia/cuda_runtime')
    import cupy as cp
    a=np.random.default_rng(1).normal(size=(128,51)).astype('f')
    g=cp.asarray(a)
    assert np.allclose(region(g,g).get(),region(a,a),atol=.0001)
    print('CUDA check passed',flush=True)
    return cp
def samples():
    xx=[];err=0
    for path in sorted(out.glob('1110*.npz')):
        with np.load(path) as f:
            for key in ['execution','test']:
                a=f[key]
                fall,up,rel,served,head,total=f[key+'stats']
                i=np.arange(len(a))
                if key=='execution':
                    err=max(err,float(np.abs(a[:,51:65]-a[:,65:]).max()))
                    keep=(i%19==0)|((fall>=0)&(i>=fall-35)&(i<max(up+70,fall+150)))
                else:
                    keep=((i%4==0)&(a[:,5]>-.92))|(i%37==0)
                xx.append(a[keep])
    print('max teacher error',err,flush=True)
    assert err<1.e-4
    return np.vstack(xx)
def fit(a,n,cp,tag):
    start=time.time()
    rng=np.random.default_rng(27)
    scale=np.array([.40,.40,.24,4.,4.,4.]+[1.4,2.,1.6,1.6,1.6,.6,.6,.5,.6,1.4,2.,1.6,1.6,1.6]+[.065]*14+[1.5]*14+[2.,3.,.45],'f')
    x=a[:,:51];y=a[:,65:]
    d=cp.asarray(np.clip(x*scale,-3,3))
    m=d[rng.choice(len(x),n,replace=False)].copy()
    def host(z):return z.get() if hasattr(z,'get') else z
    for _ in range(24):
        q=d[rng.integers(len(d),size=n*36)]
        idx=region(q,m).argmin(1)
        sums=cp.zeros_like(m)
        cp.add.at(sums,idx,q)
        counts=cp.bincount(idx,minlength=n)[:,None]
        m=cp.where(counts>0,sums/cp.maximum(1,counts),m).astype('f')
    w=np.empty((n,52,14))
    k=10
    groups=[];weights=[]
    for i in range(0,len(d),8192):
        z=region(d[i:i+8192],m)
        g=cp.argpartition(z,k,axis=1)[:,:k]
        e=cp.take_along_axis(z,g,axis=1)
        groups.append(host(g));weights.append(host(cp.exp((e.min(1)[:,None]-e)/6)))
    groups=np.vstack(groups).ravel();weights=np.vstack(weights).ravel()
    counts=np.bincount(groups,minlength=n)
    for j,it in enumerate(np.split(groups.argsort(),counts.cumsum()[:-1])):
        ix=it//k
        q=np.ones((len(ix),52))
        q[:,1:]=x[ix]
        wx=q.T*weights[it]
        cov=wx@q
        reg=np.maximum(np.diag(cov)-cov[0]**2/max(cov[0,0],1e-8),cov[0,0]*.0001)
        reg[0]=0
        w[j]=np.linalg.solve(cov+np.diag(reg*.006+1.e-6),wx@y[ix].astype('d'))
    blob=np.concatenate([scale,host(m).ravel(),w.ravel()]).astype('<f4')
    assert np.isfinite(blob).all()
    blob.tofile(out/tag)
    print(tag,n,len(a),time.time()-start,flush=True)
if __name__=='__main__':
    a=samples()
    np.save(out/'samples.npy',a)
    try:cp=backend()
    except Exception as e:print(repr(e));cp=np
    fit(a,384,cp,'joint.bin')
    fit(a,768,cp,'wide.bin')
