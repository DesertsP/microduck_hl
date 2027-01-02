"""Paired search across seated transfer, mixed pushes and repeated recovery."""
from .compare import *
from . import search
def anchor():
    k=extend(initial)
    k[27]=4;k[35]=.72
    return k
def evolve(k,rng):
    scale=np.array([0,1,1,.09,.3,.055,.035,.04,.1,4,.012,.06,.06,.4,.4,.06,.07,.04,
        .04,.008,.12,.05,0,0,0,0,0,0,.12,.12,.07,.045,.07,.06,
        .24,.12,.028,.05,.015,.009,.06,.12,.12,.4,20,.15,.06,.045])
    upper=np.r_[hi,[1.,.98,.23,.4,.12,.12,.4,.8,.8,3.,190.,.9,.4,.26]]
    lower=np.r_[lo,[-.7,.2,-.23,-.4,-.12,-.12,-.4,-.8,-.8,0.,0.,0.,0.,-.26]]
    upper[27]=4.
    amp=rng.choice([.35,.7,1.,1.65])
    active=rng.random(48)<rng.uniform(.09,.48)
    q=np.clip(np.array(k)+active*amp*scale*rng.standard_normal(48),lower,upper)
    if rng.random()<.18:q[27]=rng.choice([0,1,2,3,4,4,4])
    if rng.random()<.1:q[22]=1-q[22]
    if rng.random()<.16:q[44]=rng.uniform(75,175)
    for i in (1,9,22,27):q[i]=round(q[i])
    return np.round(q,7).tolist()
def mix(seed):
    rows=panel(seed)
    # Matching exposure across all policies; vary when the supervisor grants.
    for i,job in enumerate(rows[:24]):
        if job[2]=='live' and (i+seed//600)%4==0:
            rows[i]=job[:2]+('early' if i%3 else 'late',)
    return rows
def grant(job,actor):
    if job[-1] not in ('early','late'):return original_inputs(job,actor)
    def inject(x,*args):
        original_inputs(job,actor)(x,*args)
        if actor!='execution':
            x[:,3]=j.HEALTH
            x[job[0][3]+(25 if job[-1]=='early' else 105):,3]+=j.ENABLE+j.CLEAR
    return inject
original_inputs=j.inputs_for
def start():
    init()
    j.inputs_for=grant
def run2():
    sys.path.insert(0,str(root.parent))
    name=out/'joint02.jsonl'
    assert not name.exists()
    rng=np.random.default_rng(211)
    elite=[anchor(),extend(rank(out/'joint01.jsonl')[0])]
    elite[1][27]=4
    def when(t):return dt.datetime.fromisoformat('2027-01-02T'+t+'+08:00').timestamp()
    begin=time.time()
    pool=None;work=0
    try:
        for g in range(370):
            if time.time()>=when('12:39:00'):break
            n=4 if time.time()<when('11:35:30') else 12
            if n!=work:
                if pool:pool.shutdown()
                pool=ProcessPoolExecutor(n,initializer=start);work=n
            seed=111700000+g*600
            jobs=mix(seed)
            ks=[anchor()]+elite+[evolve(elite[i%len(elite)],rng) for i in range(6)]
            if g%3==0:
                p=anchor()
                for i in (1,2,3,4,5,6,7,8,9,27,32,33,43,44,45,46):p[i]=elite[0][i]
                ks[-1]=p
            rr,l=evaluate(pool,jobs,ks)
            cost=l.sum(1)
            # Worst deterioration gets additional weight; no historical per-pair veto.
            delta=(cost-cost[0])*np.array([2,1.7,1,.9,1,.65,1.6])
            score=delta.sum(1)+.55*np.maximum(delta,0).max(1)
            win=int(score.argmin())
            keep=[ks[win]]
            direction=np.array([1,1,1,1,1,1,1.])
            direction[[0,1,6,3,2][g%5]]=3.
            for ix in (delta@direction).argsort():
                if ks[ix] not in keep:keep.append(ks[ix])
                if len(keep)>=3:break
            if len(keep)<3:keep.append(evolve(keep[0],rng))
            elite=keep
            emit(name,dict(g=g,seed=seed,ks=ks,cost=cost.tolist(),win=win,base=summary(rr[0]),best=summary(rr[win])))
            print(g,n,round(time.time()-begin,2),round(score[win],2),summary(rr[win]),flush=True)
    finally:
        if pool:pool.shutdown()
if __name__=='__main__':run2()
