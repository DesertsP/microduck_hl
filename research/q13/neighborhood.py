"""Post-hoc sensitivity only. Fixed center chosen after observing event A.
Never use these results for plant selection or holdout rankings.
"""
from . import uncertainty as U
from .arena import *
def cases():
    origin=json.load(open(HERE/'balance/distribution01/input.json'))[418]
    yield 'center',origin
    for k,step in [('lag',1),('hip',.15),('knee',.15),('ankle',.15),('mount',.15),
         ('toe',.15),('side',.15),('root',.0005),('kp',.02),('fr',.03),('res',.02),
         ('arm',.03),('sole',.05),('kfr',.04),('afr',.04),('hull',.075),('load',.02),('volt',.12)]:
        for sign in [-1,1]:
            yield k+str(sign),dict(origin,**{k:origin[k]+sign*step})
    yield 'imudelay',dict(origin,imu=1)
    yield 'instant',dict(origin,fir=None)
    rng=np.random.default_rng(37735)
    for seed in range(160):
        for sign in [1,-1]:
            if sign==1:
                dx={k:float(rng.uniform(-1,1)*scale*.1) for k,scale in U.F.radius.items()
                    if k not in ['imu','lag','volt','load']}
            yield f'local{seed}_{sign}',dict(origin,**{k:origin[k]+sign*a for k,a in dx.items()})
def test(tag,n,release):
    d=TMP/tag;d.mkdir(exist_ok=False)
    c=list(cases())
    (d/'plan.json').write_text(json.dumps(dict(cases=c,model=MODEL,release=release)))
    jobs=[(k,i,v) for k,v in c for i in [0,1]]
    def evaluate():
        if n==1:
            U.prepare(release)
            yield from map(U.one,jobs)
        else:
            with ProcessPoolExecutor(n,initializer=U.prepare,initargs=(release,)) as pool:
                yield from pool.map(U.one,jobs,chunksize=3)
    with gzip.open(d/'rows.gz','xt') as f:
        for j,a in enumerate(evaluate(),1):
            f.write(json.dumps(a)+'\n')
            if j%100==0:print(j,flush=True)
    (d/'end.json').write_text(json.dumps(dict(n=j,sha=fingerprint(d/'rows.gz'))))
if __name__=='__main__':test(sys.argv[1],int(sys.argv[2]),len(sys.argv)>3)
