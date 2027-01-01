"""Estimate safety of the observed onset before engaging the same action.
A conditional ridge score is fitted on first cues of q09 development episodes.
"""
from .entry import *

def records(groups=REFS):
    out=[]
    beta=fixed()
    for ref in groups:
        r,i,t,p,x=readings(ref)
        # First cue uses the exact compiled constants rounded by vector().
        b=np.array([float("%.11g"%q) for q in beta[0]])
        score=x@b[:200]+b[200]
        ok=keep(p,x,True)&(p[:,6]<.117)&(p[:,5]>-1.02)&(p[:,3]>.062)&(score>.29)
        _,ix=np.unique(i[ok],return_index=True)
        obs=np.flatnonzero(ok)[ix]
        for j in obs:
            a=r[i[j]]
            out.append((ref,key(a),a,x[j],p[j],t[j]))
    return out

def fit(group=("train","x01","x04"),reg=.18):
    rows=records(group)
    x=np.stack([v[3] for v in rows])
    # Small and slow posture changes are less likely to demand takeover.
    y=np.array([float(v[2]["fall"]) for v in rows])
    w=np.array([1.75 if v[2]["success"] else 1. for v in rows])
    mu=np.average(x,axis=0,weights=w)
    sd=np.sqrt(np.maximum(np.average((x-mu)**2,axis=0,weights=w),1e-10))
    z=np.column_stack(((x-mu)/sd,np.ones(len(x))))
    h=z.T*w
    b=np.linalg.solve(h@z+np.eye(z.shape[1])*reg*w.sum(),h@y)
    coef=b[:-1]/sd
    return np.r_[coef,b[-1]-mu@coef]

def inspect():
    q=fit()
    r=records()
    d=data('a38');base=d['code']
    table={};table.update(data('a27')['h01']);table.update(data('a28')['h01']);table.update(data('a29')['h01'])
    table.update(data('a35')['f00']);table.update(data('a36')['f00'])
    for groups in (REFS[:3],REFS[3:]):
        valid=[v for v in r if v[0] in groups]
        print('inputs',len(valid),'mat',sum(v[2]['kind']=='mat' and v[2]['fall'] for v in valid))
        for candidate in (table,d['j00']):
            for th in (.2,.35,.45,.55,.65,.75,.85):
                b={k:candidate[k] for ref,k,a,x,p,t in valid if k in candidate and candidate[k]["first_trigger"]==t and x@q[:200]+q[200]>th}
                print(th,*diff(base,b))
if __name__=="__main__":inspect()

