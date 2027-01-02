"""Early roll-back at the first decline after a forward pitch peak."""
from .rebound import cue_rebound
from .entry import *

def study(ref):
    tag=sha(cue_rebound().encode())[:12]
    path=OUT/f"{ref}-peak-{tag}.npz"
    if path.exists():
        with np.load(path) as z:
            r=rows() if ref=='train' else list(read(ref))
            return r,z['i'],z['t'],z['p'],z['x'],z['peak']
    r,i,t,p,x=witness.events(ref,cue_rebound())
    # Offline shortlist. Candidate tracks this peak on every available frame.
    groups=np.r_[0,np.flatnonzero(i[1:]!=i[:-1])+1,len(i)]
    peak=np.zeros(len(i))
    for a,b in zip(groups[:-1],groups[1:]):
        peak[a:b]=np.maximum.accumulate(np.where(p[a:b,2]<=21,x[a:b,0],0.))
    keep=(peak>.049)&(x[:,1]<-.08)&(p[:,2]<=50)&(x[:,0]>-.096)&(p[:,6]<.18)
    i,t,p,x,peak=i[keep],t[keep],p[keep],x[keep],peak[keep]
    np.savez(path,i=i,t=t,p=p,x=x,peak=peak)
    return r,i,t,p,x,peak

def compile_fit(groups=("train","x01","x04"),reg=.10):
    xx=[];yy=[];weights=[]
    for ref in groups:
        r,i,t,p,x,peak=study(ref)
        f,w,g,m=mask(r)
        first=np.array([v['first10'] if v['first10'] else 9999 for v in r])
        end=np.array([v['ticks'] for v in r])
        y=f[i]&(end[i]-t>19)&(end[i]-t<93)&(first[i]-t>=3)
        ok=(first[i]-t>=2)|~f[i]
        xx.append(x[ok]);yy.append(y[ok].astype(float))
        weights.append(((1.+w[i]+g[i]+2.*y)/(np.bincount(i)[i]**.6))[ok])
    x=np.concatenate(xx);y=np.concatenate(yy);w=np.concatenate(weights)
    m=np.average(x,axis=0,weights=w)
    s=np.sqrt(np.maximum(np.average((x-m)**2,axis=0,weights=w),1e-10))
    z=np.column_stack(((x-m)/s,np.ones(len(x))))
    h=z.T*w
    b=np.linalg.solve(h@z+np.eye(z.shape[1])*reg*w.sum(),h@y)
    coef=b[:-1]/s
    return np.r_[coef,b[-1]-m@coef]

def inspect(ref,b):
    r,i,t,p,x,peak=study(ref)
    f,w,g,m=mask(r)
    first=np.array([v['first10'] if v['first10'] else 9999 for v in r])
    score=x@b[:200]+b[200]
    for th in (.25,.35,.45,.55,.65,.75):
        take=(peak>.066)&(p[:,6]<.145)&(x[:,1]<-.24)&(x[:,2]<.105)&(x[:,4]<2.)&(score>th)
        ix=np.flatnonzero(take);_,pos=np.unique(i[ix],return_index=True)
        k=ix[pos];j=i[k]
        w0=first[j]-t[k]
        print(ref,th,len(j),(w&g)[j].sum(),g[j].sum(),f[j].sum(),(f&m)[j].sum(),round(float(np.median(w0[f[j]])),1) if f[j].any() else '-')

if __name__=="__main__":
    groups=sys.argv[1:] or REFS
    for ref in groups:
        r,i,t,p,x,peak=study(ref);print(ref,len(r),len(i),flush=True)
    b=compile_fit()
    for ref in groups:inspect(ref,b)

