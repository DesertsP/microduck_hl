"""Learn protection timing and posture from paired intervention branches.
Only development data are eligible. Costs include both upper-body impacts,
support slip, leg load and the cost of interrupting a viable corrective step.
"""
from .posture import *
from .branch import start as init_fork
LOW=np.array([.315,.235,.15,0.,-.43,-.276,-.85,-.85,-.85,-.85,-.85,-.85,-.32,-.50,-.45,-.85,-.85,-.74])
HIGH=np.array([.665,.46,1.,1.,.50,.45,.85,.85,.74,.66,.85,.85,.32,.43,.276,.85,.85,.85])
NEUTRAL=np.array(pose(-.32,.26,hip=.15,knee=.32,ankle=.17,body=.6))
def cost(v,body=.62,leg=.12,escape=170):
    x=v[:,:,4:8];head,neck,trunk,feet=np.moveaxis(x,-1,0)
    risk=head+.43*np.maximum(0,head-65)+.35*neck+body*trunk+.26*np.maximum(0,trunk-43)+leg*feet
    risk+=.80*v[:,:,8]+.33*v[:,:,10]+.60*v[:,:,17]+3.*v[:,:,16]
    risk+=8.*(v[:,:,3]>.05)+110.*np.maximum(0,v[:,:,3]-.05)
    risk+=escape*v[:,:,0]+15.*(head>.2)
    return risk
def dataset(names):
    rows=anchor_rows(names)
    return [[(c,b,t) for c,b,z,t,a in rows if a[0]==j and t<287 and b['fall']] for j in range(5)]
def variants(rng,mu,scale,n):
    x=rng.standard_normal((n,len(mu)))
    x[0]=0.
    # A few coupled perturbations preserve a crouch or change neck alignment.
    x[1:4,15:18]=-x[1:4,6:9]
    x[1:4,10]=-x[1:4,9]
    return np.clip(mu+scale*x,LOW,HIGH)
def train(name,epochs=28,N=22,count=24,workers=8,body=.64,leg=.12,seed=855,source=None,initialize=None,condition=None,penalty=170,loss=cost):
    rng=np.random.default_rng(seed)
    src=source or safety_src();folder=OUT/name;folder.mkdir(exist_ok=False)
    (folder/'source.c').write_bytes(src.encode())
    cfg=dict(epochs=epochs,N=N,count=count,workers=workers,body=body,leg=leg,seed=seed,penalty=penalty,condition=condition,source=sha(src.encode()))
    (folder/'design.json').write_text(dump(cfg))
    buckets=dataset(['develop'])
    mu=np.tile(NEUTRAL,(5,1))
    if initialize is not None:mu=initialize.copy()
    scale=np.tile((HIGH-LOW)*.38,(5,1))
    common=FORECAST+[2.,2.]+[0.]*16
    begin=time.time()
    with ProcessPoolExecutor(workers,initializer=init_fork,initargs=(src,)) as pool,gzip.open(folder/'epochs.gz','xb') as f:
        for i in range(epochs):
            vectors=[variants(rng,mu[j],scale[j],N) for j in range(5)]
            groups=[[b[j] for j in rng.choice(len(b),count,replace=False)] for b in buckets]
            jobs=[(c,t,[common]+[FORECAST+list(g) for g in vectors[j]],common,59)
                  for j,group in enumerate(groups) for c,b,t in group]
            samples=np.array(list(pool.map(branch_run,jobs,chunksize=1))).reshape(5,count,N+1,-1)
            losses=[]
            for j,v in enumerate(samples):
                score=loss(v,body,leg,penalty)
                effect=score[:,1:]-score[:,:1]
                delta=effect.mean(0)
                losses.append(round(float(delta[0]),1))
                sel=np.argsort(delta)[:max(4,N//4)]
                elite=vectors[j][sel]
                mu[j]=.24*mu[j]+.76*elite.mean(0)
                scale[j]=np.maximum(.50*scale[j]+.50*elite.std(0),(HIGH-LOW)*max(.035,.15*(1-i/epochs)))
            record=dict(step=i,loss=losses,mu=mu.tolist(),sigma=scale.tolist(),vectors=np.array(vectors).tolist(),
                        cases=[[c for c,b,t in a] for a in groups],scores=samples.round(5).tolist())
            f.write((dump(record)+'\n').encode());f.flush()
            print(name,i+1,losses,round(time.time()-begin),flush=True)
    (folder/'end.json').write_text(dump(dict(elapsed=round(time.time()-begin,2),episodes=epochs*count*5*(N+1),
                  sha256=sha((folder/'epochs.gz').read_bytes()),mu=mu.tolist())))
def history(name):
    with gzip.open(OUT/name/'epochs.gz') as f:return list(map(json.loads,f))
if __name__=='__main__':
    train('care1')



