"""Predict the near-term excursion of gravity in the direction of a fall.
Separate models for translating and turning in motion and the first period of
braking. Targets come from IMU observations, including their original delays.
The fit uses only the initial 480 development machines.
"""
from .forecast import *
from . import bridge
import sys

def model(stats):
    m=stats[:392,:392]
    p=np.maximum(.00001*m[-1,-1],np.diag(m))
    p[-1]=0.
    return np.linalg.solve(m+.002*np.diag(p),stats[:392,-4:])

def estimate(name):
    path=OUT/name
    path.mkdir(exist_ok=False)
    t=time.time()
    rs,x=data()
    dll=make()
    rng=np.random.default_rng(141633)
    q=[[],[],[]]
    stats=np.zeros((3,396,396))
    n=[0,0,0]
    def flush(k):
        if not q[k]:return
        z=np.concatenate(q[k])
        stats[k]+=z.T@z
        n[k]+=len(z)
        q[k].clear()
    for r in rs:
        z=sliced(r,x)
        i=np.arange(55,len(z)-20)
        if not len(i):continue
        w=features(dll,z)
        i=i[np.hypot(z[i,3],z[i,4])<.149]
        u=i[:,None]+np.arange(6,21)
        v=z[u,3]
        radius=np.hypot(v,z[u,4])
        pv=np.max(v,axis=1)
        nv=-np.min(v,axis=1)
        ax=np.max(radius,axis=1)
        # Positive and negative along x, then extreme tilt and the signed trend.
        far=np.mean(v[:,-4:],axis=1)
        y=np.column_stack((pv,nv,ax,far))
        y[:,:3]=np.maximum(y[:,:3]-.085,0.)/.135
        y[:,:3]=np.minimum(y[:,:3],1.2)
        y[:,3]=np.clip(y[:,3]*5.,-1.2,1.2)
        mode=np.where(z[i,48]<.03,2,np.where(abs(z[i,50])>.6,1,0))
        # Constant command through this window for development targets.
        same=(abs(z[i+20,48]-z[i,48])<.015)&(abs(z[i+20,50]-z[i,50])<.1)
        keep=same&((ax>.132)|(rng.random(len(i))<.070))
        a=np.sqrt(1+4*(ax>.14)+4*(ax>.185))
        for k in range(3):
            h=keep&(mode==k)
            if not h.any():continue
            q[k].append(np.column_stack((w[i[h]],y[h]))*a[h,None])
            if len(q[k])>124:flush(k)
    for k in range(3):flush(k)
    coeff=np.array([model(s) for s in stats])
    src="static const double excursion[3][392][4]={\n"+",\n".join("{"+",\n".join("{"+",".join(format(t,'.13g') for t in g)+"}" for g in o)+"}" for o in coeff)+"};\n"
    (path/'advance.h').write_bytes(src.encode())
    put(path/'fit.json',dict(n=n,source=sha(Path(__file__).read_bytes()),feature=sha(FC.read_bytes()),
        parameters=sha(src.encode()),episodes=len(rs),data=sha((OUT/'scan/design.json').read_bytes()),elapsed=time.time()-t))
    print('fit',n,time.time()-t,flush=True)
if __name__=='__main__':estimate(sys.argv[1])
