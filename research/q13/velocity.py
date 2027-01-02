"""Causal joint velocity surrogate. Estimate with pre-rise data only."""
from . import fit_down as F
from .cross import metrics,prepare,predict
from .arena import *
def fit():
    out=[];weights=None
    for i,readx in enumerate([F.r.read12,F.C.second]):
        x=readx()
        t=int(np.flatnonzero(x['policy']=='rise')[0])
        start=t-[166,189][i]
        dq=np.diff(x['q'][start:t],axis=0)*50
        mat=np.stack([dq[4-j:len(dq)-j].ravel() for j in range(5)],1)
        y=x['w'][start+5:t].ravel()
        if weights is None:
            weights=np.linalg.lstsq(mat,y,rcond=None)[0]
            weights=np.maximum(weights,0.)
            weights/=weights.sum()
            weights=np.round(weights,6)
        test=mat@weights
        out.append(dict(n=len(y),rmse=[round(float(np.mean((v-y)**2)**.5),5) for v in [mat[:,0],mat[:,1],test]],
            corr=[round(float(np.corrcoef(v,y)[0,1]),5) for v in [mat[:,0],mat[:,1],test]]))
    return weights.tolist(),out
def gen():
    params=json.load(open(TMP/'descent01/lock.json'))
    others=json.load(open(TMP/'plant02/locked.json'))['params'][3:]
    return params+[dict(F.prior,**v) for v in others]
def launch(tag,n,release):
    dst=TMP/tag;dst.mkdir(exist_ok=False)
    weights,check=fit()
    plants=gen()
    d=dict(velocity=weights,check=check,plants=plants,model=MODEL,release=release)
    (dst/'plan.json').write_text(json.dumps(d));print(weights,check,flush=True)
    jobs=[(i,k,dict(a,fir=fir),'diff') for k,a in enumerate(plants) for i in [0,1] for fir in [None,weights]]
    with ProcessPoolExecutor(n,initializer=prepare,initargs=(release,)) as pool,gzip.open(dst/'rows.gz','xt') as f:
        for j,(k,v) in enumerate(pool.map(predict,jobs)):
            f.write(json.dumps([k+[j%2],v])+'\n')
    (dst/'end.json').write_text(json.dumps(dict(n=len(jobs),sha=fingerprint(dst/'rows.gz'))))
if __name__=='__main__':launch(sys.argv[1],int(sys.argv[2]),len(sys.argv)>3)
