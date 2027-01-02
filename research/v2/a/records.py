"""Causal dev-only sensor histories in contiguous local cache."""
from .runner import *
from terrain.bench import commands

def extra(name):
    cache=OUT/name/"observed.npy"
    assert (OUT/name/"complete.json").exists()
    if not cache.exists():
        recs=list(read(name));assert all(9620000<=r['seed']<9630000 for r in recs)
        mat=np.lib.format.open_memmap(cache,mode="w+",dtype=np.float32,shape=(len(recs),410,51))
        for i,r in enumerate(recs):
            path=OUT/name/"traces"/("-".join(map(str,key(r)))+".npy")
            y=np.load(path)
            assert r['observed_sha']==sha(y.tobytes())
            n=len(y)
            mat[i,:n,:34]=y[:,:34];mat[i,1:n,34:48]=y[:-1,34:48]
            mat[i,:n,48:]=commands(r["seed"],r["task"])[0][:n,:3]
        del mat
    return np.load(cache,mmap_mode="r")

def all_records(name):
    if name=="train":return rows(),cached()[:,:,:51]
    return list(read(name)),extra(name)

def mask(r):
    f=np.array([i["fall"] for i in r]); w=np.array([i["kind"]=="wood" for i in r]); g=np.array([i["success"] for i in r]); m=np.array([i["kind"]=="mat" for i in r])
    return f,w,g,m

def signals(o,dt=.07,n=6):
    p=o[:,:,3]+np.clip(dt*(o[:,:,2]*o[:,:,4]-o[:,:,1]*o[:,:,5]),-.3,.3)
    z=np.cumsum(np.pad(p,((0,0),(1,0))),axis=1,dtype=float)
    return (z[:,np.arange(1,z.shape[1])]-z[:,np.maximum(0,np.arange(1,z.shape[1])-n)])/n

if __name__=="__main__":
    r,o=all_records(sys.argv[1])
    sig=signals(o)
    f,w,g,m=mask(r)
    print(sys.argv[1],len(r),f.sum(),(m&f).sum())
    for th in (.075,.085,.09,.10,.11,.12):
        active=(sig<-th).any(axis=1)
        print(th,active.sum(),(active&f).sum(),(active&m&f).sum(),(active&w&g).sum(),(active&g).sum())
