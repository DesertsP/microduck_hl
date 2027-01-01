"""A69. Anticipate the backward half-swing on short, straight, low speed stops.
Require both support leg separation and persistent tracking error as well as
two independent trend scores. Keep the existing direct A59 m00 escape.
"""
from .extent import *
from .dual import generate

def variants():
    # Dual-score floors, tilt cap, authority, angular-rate bound, roll cap,
    # knee and recent knee thresholds, cross-axis cap, exponential gain,
    # tracking lag threshold, minimum negative 120ms projection.
    return {f'p{i:02}':[rv,cr,tilt,.18,hi,roll,sep,msep,cross,.72,lag,lean]
      for i,(rv,cr,tilt,hi,roll,sep,msep,cross,lag,lean) in enumerate((
        (.245,.44,.136,2.45,.070,.215,.155,2.35,1.36,.112),
        (.26,.46,.135,2.45,.068,.225,.160,2.3,1.45,.115),
        (.285,.45,.132,2.36,.062,.245,.175,2.2,1.55,.118),
        (.29,.49,.13,2.4,.065,.21,.17,2.15,1.45,.110),
        (.27,.48,.135,2.45,.065,.205,.19,2.,1.68,.12),
        (.30,.50,.135,2.45,.062,.21,.16,2.1,1.42,.112),
        (.285,.47,.13,2.20,.062,.20,.17,2.1,1.5,.12),
        (.31,.52,.128,2.20,.06,.23,.19,2.,1.45,.118),
      ))}

def qualify(p,x,pk,b,k):
    z=x@b[:,:200].T+b[:,200]
    return ((p[:,2]>=7)&(p[:,2]<=30)&(p[:,6]<k[2])&(p[:,9]<.24)&(p[:,7]<=.32)&(pk>.057)&
       (x[:,0]<.052)&(x[:,0]>-.072)&(x[:,1]<-.60)&(x[:,1]>-k[4])&(x[:,2]<k[5])&
       (x[:,41]<-.46)&(pk-x[:,0]>.035)&(x[:,4]<=2.)&(x[:,0]+.12*x[:,1]<-k[11])&
       (np.hypot(x[:,3],x[:,4])<k[8])&(x[:,7]>k[6])&(x[:,47]>k[7])&(x[:,53]>k[10])&
       (z[:,0]>k[0])&(z[:,1]>k[1]))

def subset(ref,b,v):
    r,i,t,p,x,pk=proposal(ref)
    d={}
    for n,k in v.items():
        ids=np.flatnonzero(qualify(p,x,pk,b,k))
        pos=ids[np.unique(i[ids],return_index=True)[1]]
        d[n]={key(r[i[j]]):(int(t[j]),r[i[j]]) for j in pos}
    return d

def survey():
    b=fused.load_fit()
    v=variants()
    sets=[subset(ref,b,v) for ref in REFS]
    for n in v:
        g={c:y for z in sets for c,y in z[n].items()}
        f=[r for t,r in g.values() if r["fall"]]
        print(n,len(g),len(f),sum(r["kind"]=="mat" for r in f),sum(r["success"] for t,r in g.values()),Counter(r["task"] for r in f))
if __name__=="__main__":survey()

