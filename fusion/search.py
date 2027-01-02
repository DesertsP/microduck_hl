"""Mixed population. Each mutation competes on the same complete multi-task panel."""
from .lab import *
import datetime as dt,os
lo=np.array([1,2,.6,.12,.2,.03,.32,.48,-.5,4,.015,-.36,-.36,-2,-2,-.4,-.5,.065,-.08,-.08,0,-.5,0,10,2,10,3,0,-.7,-.65,-.4,-.3,-.5,-.5])
hi=np.array([1,11,12,.96,3,.95,.83,.92,1,70,.14,.36,.36,2,2,.4,.5,.33,.65,.08,1,.5,1,44,12,50,25,2,1,.65,.7,.48,.5,.5])
def mutate(k,rng,step):
    k=np.array(k,float)
    mask=rng.random(len(k))<rng.uniform(.17,.85)
    k+=step*(hi-lo)*mask*rng.normal(size=len(k))
    if rng.random()<.25:k[27]=rng.integers(3)
    if rng.random()<.2:k[22]=1-k[22]
    k=np.clip(k,lo,hi)
    for i in (1,9,22,27):k[i]=round(k[i])
    return np.round(k,6).tolist()
def panel(seed,size=1):
    rng=np.random.default_rng(seed)
    rows=[]
    for i in range(size):
        a=seed+i*512
        cases=[t for t in j.grid(a,432,[1.2],False) if t[1] in j.TASKS[1:-1]]
        rng.shuffle(cases)
        for ix,c in enumerate(cases[:24]):
            v=([0.]+j.LEVELS+[.68,.84,1.,1.2]*3+[1.2,.84])[ix]
            tag=['live']*18+['again','again','again','cancel','live','live']
            rows.append((c[:-1]+(v,),int(1+rng.integers(2)),tag[ix]))
        rows.extend(b.C.disturbances(a+450,1))
        rows.extend(list(b.design(a+460,1))[::4])
    return rows
def loss(v,job):
    if 'done' in v:
        return np.array([0,0,0,0,0,0,12*v['fall']+4*(not v['done'])+1.5*bool(v['hard'])+.08*(v['jump'] or 0)])
    f,u,r,t=[v[n] for n in ('fall','stable','relapse','served')]
    fell=f>=0
    live=job[2]!='cancel'
    fail=fell and u<0
    dt=(u-f)*.02 if fell and not fail else (24 if fail else 0)
    lag=(t-f)*.02 if t>=0 else (24 if fell and live else 0)
    gain=min(1.,max(-1.,v['effective']/(6. if v['axis']=='rad' else 1.4)))
    return np.array([12*fell,12*fail+9*(r>=0)+4*(not v['stable_end'])+3*(v['blocked']>=0),
        .65*dt+.23*lag+.27*v['idle'],.14*v['head_ns']+.035*v['sum_ns']+.009*v['peaks'][0]+.007*v['peaks'][2],
        5*(fell and live and t<0)-1.5*gain,
        .002*v['clip']+.18*v['slip']+.1*v['rms']+2*v['delta'],0.])
def evaluate(pool,jobs,ks):
    tasks=[(job,[k]) for job in jobs for k in ks]
    values=list(pool.map(probe,tasks,chunksize=2))
    rr=[[v[0] for v in values[i::len(ks)]] for i in range(len(ks))]
    losses=np.array([[loss(v,job) for v,job in zip(a,jobs)]for a in rr])
    assert np.isfinite(losses).all()
    return rr,losses
def emit(log,o):
    with log.open('a') as f:f.write(json.dumps(o,allow_nan=False,default=float)+'\n')
def run(name,until,workers=10,offset=0):
    log=out/(name+'.jsonl')
    assert not log.exists()
    end=dt.datetime.fromisoformat('2027-01-02T'+until+'+08:00').timestamp()
    rng=np.random.default_rng(20270102+offset)
    sys.path.insert(0,str(root.parent))
    elites=[initial.copy() for _ in range(3)]
    for i,k in enumerate(elites):k[27]=i
    elites.append(initial.copy());elites[-1][9]=36
    start=time.time()
    with ProcessPoolExecutor(workers,initializer=init) as pool:
        for g in range(420):
            if time.time()>=end:break
            seed=111100000+offset+g*600
            jobs=panel(seed)
            children=[]
            for i in range(7):
                p=elites[i%len(elites)]
                if i==6:p=np.where(rng.random(len(p))<.45,p,elites[0]).tolist()
                children.append(mutate(p,rng,[.04,.08,.17,.28,.1,.065,.03][i]))
            ks=[initial]+elites+children
            rr,l=evaluate(pool,jobs,ks)
            cost=l.sum(1)
            order=cost.sum(1).argsort()
            keep=[]
            for idx in order:
                if ks[idx] not in keep:keep.append(ks[idx])
                if len(keep)>=3:break
            aux=np.array([1,1,1,1,1,1,1.])
            aux[[0,1,2,3,6][g%5]]=4.
            for idx in (cost@aux).argsort():
                if ks[idx] not in keep:keep.append(ks[idx]);break
            elites=keep
            emit(log,dict(g=g,seed=seed,ks=ks,cost=cost.tolist(),win=int(order[0]),base=summary(rr[0]),best=summary(rr[order[0]])))
            print(g,round(time.time()-start,1),round(float(cost[0].sum()-cost[order[0]].sum()),2),summary(rr[order[0]]),flush=True)
if __name__=='__main__':run(sys.argv[1],sys.argv[2],int(sys.argv[3]),int(sys.argv[4]))
