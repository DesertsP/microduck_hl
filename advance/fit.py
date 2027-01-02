from .study import *
from impulse.local import partitions,region,features
def samples():
    a=np.load(STORE/'train/xy.npy',mmap_mode='r')
    rows=list(map(json.loads,gzip.open(STORE/'train/index.gz')))
    end=np.array([min([v for v in [r['at'],r['at5']//4,350] if v>=0]) for c,r in rows])
    t=np.arange(350)
    onset=np.array([c[3] for c,r in rows])[:,None]
    # Include recovery and commands, thin repeated rest samples.
    keep=(t<end[:,None])&(((t>=onset)&(t<onset+80))|((t>=48)&(t<=260)&(t%2==0))|(t%9==0))
    return a[keep]
def metric(x,v):
    scales,d=features(x)
    if v==1:
        scales=np.array([.6,.6,.3,9,9,2]+[3,6,3,3,3,1,1,1,1,3,6,3,3,3]+
                        [.1]*14+[2.5,4,2,2,2,1,1,1,1,2.5,4,2,2,2]+[4,7,.8],'f')
    return scales,np.clip(x*scales,-3,3)
def fit(name,a,n=192,v=1,ridge=.01,k=6,temp=5.):
    st=time.time()
    x=a[:,:51];y=a[:,51:]
    sc,d=metric(x,v)
    m=partitions(d[::2],n,np.random.default_rng(5))
    print(name,len(x),'clusters',time.time()-st,flush=True)
    groups=np.empty((len(x),k),np.int32)
    dist=np.empty((len(x),k),'f')
    for i in range(0,len(x),4096):
        z=region(d[i:i+4096],m)
        idx=np.argpartition(z,k,axis=1)[:,:k]
        groups[i:i+4096]=idx
        dist[i:i+4096]=np.take_along_axis(z,idx,axis=1)
    w=np.empty((n,52,14))
    group=groups.ravel()
    index=group.argsort()
    cnt=np.bincount(group,minlength=n)
    weights=np.exp(-(dist-dist.min(1)[:,None])/temp).ravel()
    for j,it in enumerate(np.split(index,cnt.cumsum()[:-1])):
        ix=it//k
        q=np.empty((len(ix),52))
        q[:,0]=1.;q[:,1:]=x[ix]
        wx=q.T*weights[it]
        cov=wx@q
        reg=np.maximum(np.diag(cov)-cov[0]**2/max(cov[0,0],1e-8),cov[0,0]*.0001)
        reg[0]=0
        w[j]=np.linalg.solve(cov+np.diag(reg*ridge+1.e-6),wx@y[ix].astype('d'))
    blob=np.concatenate([sc,m.ravel(),w.ravel()]).astype('<f4')
    folder=STORE/name;folder.mkdir(exist_ok=False)
    (folder/'regions.bin').write_bytes(blob.tobytes())
    (folder/'fit.json').write_text(dump(dict(n=n,v=v,ridge=ridge,k=k,temp=temp,sha=sha(blob.tobytes()))))
    print(name,cnt.min(),cnt.max(),time.time()-st,flush=True)
def readfit(name):
    folder=STORE/name
    meta=json.loads((folder/'fit.json').read_bytes())
    blob=(folder/'regions.bin').read_bytes()
    assert sha(blob)==meta['sha']
    return meta['n'],np.frombuffer(blob,'<f4')
if __name__=='__main__':
    a=samples()
    fit('b1',a)
    fit('b2',a,384,0,.005)
    fit('b3',a,512,1,.002,4,2.)

