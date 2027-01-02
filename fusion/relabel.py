"""Recover from actual soft states. Policy inputs include pre-branch action history."""
from .fork import *
from .collect import queries
def start():
    boot()
    queries.init_net()
def sample(job):
    from . import fork
    at=job[0][3]+70
    fork.config(fork.dll.long_soft,j.lab.policies['execution'],2)
    setp(initial)
    r,y,z,l,q,s=j.trial(job,'test',True)
    if l[at-1,0]!=1 or r['fall']<0 or r['fall']>=at:return None
    end=min(len(y),max(at+120,r['stable']+45))
    x=np.column_stack((y[at:end,16:50],y[at-1:end-1,50:64],s[at:end])).astype('f')
    a=y[at:end,50:64].astype('f')
    assert np.max(abs(queries.ask(x)-a))<1.e-4
    return np.column_stack([x,a,a]),r['stable']>=0 and r['relapse']<0,r['served']>=0,r['head_ns']
if __name__=='__main__':
    sys.path.insert(0,str(root.parent))
    jobs=[job for i in range(8) for job in j.schedule(111400000+i*500) if job[-1]=='live' and job[0][-1]>=.84]
    data=[]
    with ProcessPoolExecutor(3,initializer=start) as pool:
        for i,r in enumerate(pool.map(sample,jobs,chunksize=4)):
            if r is not None:data.append(r)
            if i%500==0:print(i,len(data),flush=True)
    a=np.vstack([x for x,ok,served,head in data if ok])
    best=np.vstack([x for x,ok,served,head in data if ok and served and head<6])
    print('clean',len(a),'quality',len(best),flush=True)
    np.savez(out/'branch.npz',clean=a,quality=best)
    from .fit import fit,backend
    cp=backend()
    d=np.load(out/'samples.npy')
    extra=np.load(out/'exact.npz')['x']
    fit(np.vstack([d,a,best,extra]),768,cp,'branch.bin')
    fit(np.vstack([d[::3],a,extra]),1152,cp,'direct.bin')
