"""Post hoc paired offline test only. Preserve STOP and the frozen service unchanged.
Compare CANCEL of the velocity task while the arena still permits getting up.
No hardware inputs, bus, emergency stop, takeover or operator interlocks are changed.
"""
from . import journey as j
from .journey import *
from .journey_stats import matched,summary
from .verify import records

def jobs():
    for c,kind,tag in schedule():
        if tag=='stop':yield c,kind,'cancel'
def compare(job):
    c,k,t=job
    _,v=execute(job)
    # On the C adapters only, keep publishing the old token and nonzero speeds
    # from the frame after cancellation. The motion task must remain latched off.
    for i,actor in enumerate(KEYS[:2]):
        def stale(x,*args):
            inputs_for(job,actor)(x,*args)
            x[251:,:3]=COMMANDS[c[1]]
        sim=j.lab.sims['full']
        speeds=np.empty((N,3))
        sim.lib.navigator(speeds.ctypes.data,i,k,c[3])
        y,_,log,*_=j.lab.simulate(c,actor,length=N,extra=stale)
        # Base logging exposes the raw input before manage_r zeros the local copy.
        # Only soft records the accepted task velocity. Check full physics hashes for both.
        if i==1:assert not log[250:,3].any()
        v[i]['stale_equal']=sha(y.tobytes())==v[i]['hash']
    return job,v
def run(n):
    path=OUT_J/'halt'
    src=locked()
    cases=list(jobs())
    path.mkdir()
    cfg=dict(stamp(src),jobs=cases,comparison=sha(Path(__file__).read_bytes().replace(b'\r\n',b'\n')))
    (path/'design.json').write_text(dump(cfg))
    with ProcessPoolExecutor(n,initializer=setup_world,initargs=(src,)) as pool,gzip.open(path/'pairs.jsonl.gz','xb') as f:
        for i,x in enumerate(pool.map(compare,cases,chunksize=2),1):
            f.write((dump(x)+'\n').encode())
            if i%84==0:print('cancel',i,flush=True)
    (path/'end.json').write_text(dump(dict(n=i,episodes=i*5,sha256=sha((path/'pairs.jsonl.gz').read_bytes()))))
def table():
    trial=matched(OUT_J/'trials',list(schedule()))
    path=OUT_J/'halt'
    d=json.loads((path/'design.json').read_bytes())
    assert d.pop('comparison')==sha(Path(__file__).read_bytes().replace(b'\r\n',b'\n'))
    assert d==json.loads(dump(dict(stamp(locked()),jobs=list(jobs()))))
    compare_rows=list(records(path))
    normal=[(job,v) for job,v in trial if job[-1]=='stop']
    assert len(normal)==len(compare_rows)==336
    for ((c,k,t),a),(job,b),spec in zip(normal,compare_rows,d['jobs'],strict=True):
        assert job==spec and [c,k,'cancel']==job
        for i,(x,y) in enumerate(zip(a,b,strict=True)):
            assert x['prefix5']==y['prefix5']
            if i==2:assert x==y
            else:assert y['stale_equal']
    out=[]
    for name,g in [('stop',normal),('cancel',compare_rows)]:
        for label,subset in [('all',g),('common',[(job,v) for job,v in g if all(x['fall']>=0 for x in v)])]:
            out+=summary(subset,(name,label))
    writecsv(OUT_J/'halt.csv',out)
    for x in out:print(*(x[k] for k in 'group subset actor n fallen stable ready release blocked final_stable relapse stale'.split()))
if __name__=='__main__':
    if len(sys.argv)>1:run(int(sys.argv[1]))
    table()
