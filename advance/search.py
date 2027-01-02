"""Paired development-only feedback search, with replay of weaker impulses."""
from .race import *
from .reward import dense,motion
from . import race as api
def evaluate(job):
    case,cfg=job
    model,k=cfg
    if model not in api.bank:api.bank[model]=readfit(model)
    n,b=api.bank[model]
    knob=np.array(k,float)
    lab=api.lab
    lab.dll.set_b(n,b.ctypes.data,knob.ctypes.data)
    d=lab.simulate(case,'test')
    y=d[0]
    r=score(case,d)
    m=motion(y,49,249,d[5][0][2])
    r['gain']=m['gain'];r['sw']=m['steps'];r['dense']=round(dense(case,d,r),5)
    return r
def energy(rows,data):
    values=[]
    for (c,b),r in zip(rows,data):
        target=b['full_execution']['fall']
        gain=max(0,min(1,r['gain']/.42))
        steps=min(1,r['sw']/5.)
        values.append((c[-1],r['fall']-float(target),r['dense'],gain*steps,r['success'],bool(r['hard']),r['fall']))
    a=np.array(values)
    clean=a[:,0]==0
    cost=0
    for mask in [a[:,0]<=.34, (a[:,0]>.34)&(a[:,0]<=.54),a[:,0]>.54]:
        if mask.any():cost+=max(0,a[mask,1].mean())*.16
    # Auxiliary terms bias ties toward stable moving solutions.
    cost+=a[:,1].mean()-.075*a[:,2].mean()-.035*a[:,4].mean()+.018*a[:,5].mean()
    if clean.any():cost+=.42*a[clean,6].mean()-.145*a[clean,3].mean()
    return round(float(cost),7)
def generate(rng,dev,stage,size):
    # Retain all strengths while shifting emphasis toward extreme pushes.
    groups=[[0.],[.14,.24,.34],[.44,.54],[.68,.84],[1.,1.2]]
    ratios=[[.23,.24,.27,.19,.07],[.16,.15,.32,.25,.12],[.12,.12,.24,.30,.22]][stage]
    counts=np.diff(np.r_[0,np.round(size*np.cumsum(ratios)).astype(int)])
    out=[]
    for group,count in zip(groups,counts):
        opts=[i for i,(c,b) in enumerate(dev) if c[-1] in group]
        out.extend(rng.choice(opts,size=count,replace=False).tolist())
    return out
def evolve(name,initial,ranges,rounds=32,size=80,pop=12,workers=8,seed=724,bench='dev'):
    dev=[(c,r) for c,r in suite.read(bench) if c[1] in TASKS[1:-1]]
    assert all(91000000<=c[0]<92000000 for c,r in dev)
    rng=np.random.default_rng(seed)
    src=source()
    folder=STORE/name;folder.mkdir(exist_ok=False)
    (folder/'code.c').write_bytes(src.encode())
    (folder/'meta.json').write_text(dump(dict(initial=initial,ranges=ranges,rounds=rounds,size=size,pop=pop,seed=seed,bench=bench,source=sha(src.encode()))))
    model,k=initial
    ids=list(ranges);sigma,lo,hi=np.array(list(ranges.values())).T
    center=np.array(k,float)
    p=len(ids);cov=np.eye(p)
    best=center.copy()
    st=time.time()
    Lab(source=src)
    with ProcessPoolExecutor(workers,initializer=init,initargs=(src,)) as pool,(folder/'search.jsonl').open('x') as log:
        for it in range(rounds):
            stage=it*3//rounds
            indices=generate(rng,dev,stage,size)
            rows=[dev[i] for i in indices]
            scale=.95-.57*(it/rounds)
            z=rng.multivariate_normal(np.zeros(p),cov,(pop-2)//2)
            step=np.concatenate([z,-z],axis=0)
            params=np.tile(center,(pop,1))
            params[2:,ids]=np.clip(center[ids]+sigma*scale*step,lo,hi)
            params[1]=best
            configs=[(model,v.tolist()) for v in params]
            jobs=((c,cfg) for cfg in configs for c,b in rows)
            data=list(pool.map(evaluate,jobs,chunksize=5))
            with gzip.open(folder/f'{it}.gz','xb',compresslevel=1) as f:
                for x in data:f.write((dump(x)+'\n').encode())
            groups=[data[i*size:(i+1)*size] for i in range(pop)]
            costs=np.array([energy(rows,g) for g in groups])
            order=costs.argsort()
            best=params[order[0]]
            elite=order[:pop//3]
            wt=np.log(len(elite)+.5)-np.log(np.arange(1,len(elite)+1))
            wt/=wt.sum()
            selected=params[elite][:,ids]
            diff=(selected-center[ids])/sigma/scale
            cov=.87*cov+.1*((diff.T*wt)@diff)+.03*np.eye(p)
            center[ids]+=.79*(wt@selected-center[ids])
            log.write(dump(dict(it=it,indices=indices,configs=configs,cost=costs.tolist(),center=center.tolist(),best=best.tolist()))+'\n');log.flush()
            print(name,it,round(time.time()-st),costs[0],costs.min(),sum(r['fall'] for r in groups[order[0]]),sum(r['full_execution']['fall'] for c,r in rows),flush=True)
def get(name,it=-1,field='center'):
    z=json.loads((STORE/name/'search.jsonl').read_text().splitlines()[it])
    return z['configs'][0][0],z[field]
DEFAULT={2:(.25,-3.,-.55),4:(.05,.28,.85),5:(.055,.48,.93),6:(.023,.10,.29),7:(.012,.005,.085),8:(.022,.77,.99),9:(.14,.0,1.),
         21:(.09,-.32,.4),22:(.09,-.32,.4),23:(.09,-.32,.4),24:(.09,-.32,.4),25:(.007,-.024,.024),26:(.007,-.024,.024),27:(.08,-.25,.35),28:(.055,-.22,.24),29:(.055,-.16,.18)}
WALK={10:(.1,-.6,.2),11:(.15,-1.,.4),12:(.08,-.67,.1),13:(.095,.08,.8),14:(.02,-.06,.06),15:(.07,-.3,.4),16:(.07,-.15,.34),17:(.065,-.51,.04),18:(.06,-.27,.24),19:(.075,-.15,.49),20:(.065,-.2,.44)}
def start(model,route=0):
    meta=json.loads((STORE/model/'fit.json').read_text())
    return config(model,route,1.,meta['k'],meta['temp'],.195,.78,k13=.39,k12=-.31,k10=-.17,k17=-.24,k19=.23,k20=.14,k8=.925)

