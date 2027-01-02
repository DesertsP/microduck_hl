"""Locked supplemental factors, not pooled with independent primary panels.
Same chassis and disturbance clock under all four delay combinations, with and
without the velocity FIR replacement. Includes one post-handoff push."""
from .holdout import *
def keys(n):
    for j in range(n):
        for lag in [3,6]:
            for imu in [0,1]:
                head=(15150000+j,[16,39,109][j%3],False,'base',['wood','mat','patch'][j//3%3],0,False)
                for phase,amount in [(100,0.)]+[(t,s*[.21,.26,.29][j//9%3])for t in [80,146,185,203]for s in [-1,1]]:
                    yield head+(phase,amount,lag,imu)
def init(lock,profile):
    setup_locked(lock,profile)
    sim=A.obj.seat.sim
    orig=sim.reset
    def reset(*args,**kw):
        c=orig(*args,**kw)
        c.lag,c.imu_lag=delays
        return c
    sim.reset=reset
def worker(item):
    global delays
    k,names=item
    delays=k[9:]
    _,g=action((k[:9],names))
    assert all(v['lag']==delays[0]*5 and v['imu']==delays[1]*20 for v in g.values())
    return k,g
def launch(w,n,profile):
    lock=DIR/'freeze'
    tag='factor_'+profile
    d=OUT/tag;d.mkdir(exist_ok=False)
    grid=list(keys(n));meta=stamp(tag,grid,lock,profile)
    meta['driver_factor']=fingerprint(__file__)
    (d/'plan.json').write_text(json.dumps(meta))
    start=time.time()
    with ProcessPoolExecutor(w,initializer=init,initargs=(lock,profile))as pool,gzip.open(d/'stats.gz','xt',compresslevel=2)as h:
        for i,(k,g) in enumerate(pool.map(worker,((k,meta['names']) for k in grid),chunksize=3),1):
            assert k==grid[i-1]
            h.write(json.dumps([k,g],allow_nan=False,separators=(',',':'))+'\n')
            if not i%400:print(tag,i,len(grid),round(time.time()-start),flush=True)
    assert i==len(grid)
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'),seconds=time.time()-start)))
if __name__=='__main__':
    for p in ['original','fir']:launch(int(sys.argv[1]),int(sys.argv[2]),p)
