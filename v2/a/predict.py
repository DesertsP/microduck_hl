"""Offline time-to-intervention analysis using a causal signal summary.
A small regularized linear score distinguishes sustained risk at a stop.
Only IMU, servo, previous requests and current commands enter the summary.
"""
from .records import *

def direct(o):
    X=np.moveaxis(o,-1,0)
    g=X[3]
    rate=X[2]*X[4]-X[1]*X[5]
    e=np.abs(X[6:20]-X[34:48])
    v=np.abs(X[20:34])
    chain=[2,3,4,11,12,13]
    side=[0,1,9,10]
    return np.stack((g,rate,abs(X[4]),abs(X[0]),abs(X[2]),abs(g),abs(rate),
        abs(X[9]+X[18]),abs(X[8]+X[17]),abs(X[10]+X[19]),
        X[8]-X[17],X[9]-X[18],X[10]-X[19],
        e[chain].sum(0),e[side].sum(0),v[chain].sum(0),v[side].sum(0),
        X[48],abs(X[50]),abs(X[3]+rate*.12)),axis=-1)

def features(ref,when="stop",width=42):
    path=OUT/f"{ref}-{when}-{width}.npz"
    if path.exists():
        with np.load(path) as z:return z['i'],z['t'],z['x']
    r,o=all_records(ref)
    stop=np.array([310 if v['task'].startswith('turn') else 250 for v in r])
    end=np.array([v['ticks'] for v in r])
    id0=np.arange(len(r)); valid=end>=stop+1
    if when=="stop":
        ticks=stop[valid,None]+np.arange(-128,width)[None,:]
        ids=id0[valid]
    else:raise ValueError(when)
    a=np.zeros((len(ids),80))
    pts=[]
    for j in range(ticks.shape[1]):
        h=ticks[:,j]
        v=direct(o[ids,h].astype(float))
        x=np.column_stack((v,v**2))
        a[:,:40]+=.28*(x-a[:,:40])
        a[:,40:]+=.07*(x-a[:,40:])
        if j>=128:pts.append(np.column_stack((v,a)))
    seq=np.stack(pts,axis=1)
    obs=ticks[:,-width:]
    mask=(obs<end[ids,None])&(abs(seq[:,:,0])<.16)&(seq[:,:,2]<.16)
    i,j=np.where(mask)
    ret=(ids[i],obs[i,j],seq[i,j])
    np.savez(path,i=ret[0],t=ret[1],x=ret[2])
    return ret

def fit(group=("train",),reg=.05):
    batches=[];labels=[]
    for ref in group:
        rows=all_records(ref)[0]
        i,t,x=features(ref)
        f,w,g,m=mask(rows)
        left=np.array([v['ticks'] for v in rows])[i]-t
        # Positive if the q09 motion will diverge and enough reaction time remains.
        ok=(left>11)|~f[i]
        batches.append(x[ok]);labels.append((f[i]&(left>11))[ok])
    x=np.vstack(batches);out=np.concatenate(labels).astype(float)
    mu=x.mean(0);sd=np.maximum(x.std(0),.0001);z=(x-mu)/sd
    z=np.column_stack((z,np.ones(len(z))))
    # Ridge least squares with additional weight on original failures.
    w=1.+out*8
    wx=w[:,None]*z
    beta=np.linalg.solve(wx.T@z+np.eye(z.shape[1])*reg*w.sum(),wx.T@out)
    coef=beta[:-1]/sd
    return np.r_[coef,beta[-1]-mu@coef]

def evaluate(ref,beta):
    r,o=all_records(ref)
    i,t,x=features(ref)
    f,w,g,m=mask(r)
    score=x@beta[:-1]+beta[-1]
    valid=(x[:,0]>.04)&(x[:,0]<.148)&(x[:,2]<.125)&(abs(x[:,1])<1.4)
    for th in [.4,.5,.6,.7,.8,.9,1.,1.1]:
        onset=np.full(len(r),900)
        hit=valid&(score>th)
        np.minimum.at(onset,i[hit],t[hit])
        active=onset<900
        remaining=np.array([v['ticks'] for v in r])-onset
        print(ref,th,active.sum(),(active&w&g).sum(),(active&g).sum(),(active&f).sum(),(active&f&m).sum(),(active&f&m&(remaining>18)).sum(),round(float(score[valid&w[i]&g[i]].max()),3))

if __name__=="__main__":
    beta=fit(tuple(sys.argv[1:]) if len(sys.argv)>1 else ("train",))
    for ref in ("train","x01"):evaluate(ref,beta)

