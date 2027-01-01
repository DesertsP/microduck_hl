"""Interpolate local state-feedback regulators with a compact nearest-region stencil."""
from .queries import *
def data(names):
    xx=[];yy=[]
    for name in names:
        t=np.load(CACHE/(name+'_teacher.npz'))
        x,y=t['x'],t['y']
        good=(np.linalg.norm(x[:,3:5],axis=1)<.50)&(np.linalg.norm(x[:,:2],axis=1)<7)
        xx.append(x[good]);yy.append(y[good])
    return np.vstack(xx),np.vstack(yy)
def region(x,m):
    d=(x*x).sum(1)[:,None]+(m*m).sum(1)-2*(x@m.T)
    return d
def features(x):
    # fixed scales and truncation reduce sensitivity to outliers and sensor lag
    scales=np.array([.48,.48,.24,7.,7.,1.]+
         [2.,4.,2.9,2.4,2.5,.4,.4,.3,.4,2.,4.,2.9,2.4,2.5]+
         [.04,.1,.1,.095,.075,.01,.01,.01,.01,.04,.1,.1,.095,.075]+
         [1.5,2.,2.1,2.,1.8,.2,.2,.2,.2,1.5,2.,2.1,2.,1.8]+
         [1.,3.,.35],'f')
    return scales,np.clip(x*scales,-2,2)
def partitions(d,n,rng):
    idx=rng.choice(len(d),n,replace=False)
    m=d[idx].copy()
    for i in range(30):
        x=d[rng.integers(len(d),size=n*80)]
        assign=region(x,m).argmin(1)
        j=assign.argsort()
        pos=np.bincount(assign,minlength=n)
        valid=np.flatnonzero(pos)
        acc=np.add.reduceat(x[j],pos.cumsum()[valid]-pos[valid],axis=0)
        m[valid]=.3*m[valid]+.7*acc/pos[valid,None]
    return m
def identify(name,n,names,ridge=.01,neighbors=6):
    folder=OUT/name;folder.mkdir(exist_ok=False)
    x,y=data(names)
    scales,d=features(x)
    rng=np.random.default_rng(5)
    m=partitions(d[::2],n,rng)
    print('centers',n,len(x),flush=True)
    groups=np.empty((len(x),neighbors),int)
    dist=np.empty((len(x),neighbors),'f')
    for i in range(0,len(x),4096):
        z=region(d[i:i+4096],m)
        idx=np.argpartition(z,neighbors,axis=1)[:,:neighbors]
        groups[i:i+4096]=idx
        dist[i:i+4096]=np.take_along_axis(z,idx,axis=1)
    w=np.empty((n,52,14))
    group=groups.ravel()
    index=group.argsort()
    cnt=np.bincount(group,minlength=n)
    weights=np.exp(-dist/5.).ravel()
    for j,it in enumerate(np.split(index,cnt.cumsum()[:-1])):
        ix=it//neighbors
        q=np.empty((len(ix),52))
        q[:,0]=1.;q[:,1:]=x[ix]
        wx=q.T*weights[it]
        cov=wx@q
        reg=np.maximum(np.diag(cov)-cov[0]**2/max(cov[0,0],1e-8),cov[0,0]*.0025)
        w[j]=np.linalg.solve(cov+np.diag(reg*ridge+1.e-6),wx@y[ix].astype('d'))
    a=np.concatenate([scales,m.ravel(),w.ravel()]).astype('<f4')
    (folder/'regions.bin').write_bytes(a.tobytes())
    (folder/'fit.json').write_text(dump(dict(n=n,names=names,ridge=ridge,neighbors=neighbors,sha=sha(a.tobytes()))))
    print(name,cnt.min(),cnt.max(),flush=True)
def raw(tag):
    folder=OUT/tag
    meta=json.loads((folder/'fit.json').read_bytes())
    blob=(folder/'regions.bin').read_bytes()
    assert sha(blob)==meta['sha']
    return meta['n'],np.frombuffer(blob,'<f4')
if __name__=='__main__':
    identify('local1',192,['bank','mentor'])

