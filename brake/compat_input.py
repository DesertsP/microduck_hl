"""Simulated new-command interface test. No deployment interface.
The harness declares a clear synthetic arena for the native supervisor only.
No real permissions, route planner, robotd, physical devices or service writes."""
from .holdout import *
from . import compat as X,continuation as T
N=NAMES+['locked']
FN=ct.CFUNCTYPE(ct.c_int,*([ct.c_void_p]*4))
def init():
    global supervised
    with patch.object(T,'setup_locked',lambda lock,profile:X.setup()):
        T.init_extra(None,'next')
    X.adv.task_r.argtypes=[ct.c_void_p]*4+[ct.c_int]*4
    def step(p,s,o,u):
        global seq
        seq+=1
        return X.adv.task_r(p,s,o,u,127,packet,5,seq)
    supervised=FN(step)
    def wrap(fn):
        def capture(*args):
            y=fn(*args)
            hist.append(hashlib.sha256(y[:-200].tobytes()).hexdigest())
            return y
        return capture
    A.raw=wrap(A.raw);A.session=wrap(A.session)
def assess(k):
    global hist,seq,packet
    T.seen=[];hist=[];T.spec=k
    packet=1|4|8|512|1024  # MANUAL CURRENT PATH VALID OPEN, simulated clear arena
    _,g=D.one((k[:7],N))
    for suffix,fn in [('_advance',X.adv.candidate),('_service',supervised)]:
        with patch.object(A.obj,'default',fn),patch.object(H,'orig',fn),patch.object(H.lib,'candidate',fn):
            for n,src in [('teacher_joint','onnx'),('student','student'),('locked','locked')]:
                seq=0
                g[n+suffix]=H.execute(k[:7],src)
                assert hist[-1]==hist[N.index(n)]
    assert len(T.seen)==len(hist)==len(g)
    for a,b in zip(g.values(),T.seen):
        assert a['lag']==k[7]*5 and a['imu']==k[8]*20
        a.update(b)
    return summary(k,g)
def launch(n,count,tag):
    sys.path.insert(0,str(DIR.parent))
    d=OUT/tag;d.mkdir(exist_ok=False)
    grid=list(T.make_keys(15240000,count,'next'))
    meta=stamp(d.name,grid,DIR/'freeze','original')
    names=N+[x+y for y in ('_advance','_service')for x in ('teacher_joint','student','locked')]
    meta.update(advance=X.inspect()[1],revision=X.REV,script=fingerprint(__file__),names=names,synthetic_packet=1549)
    (d/'plan.json').write_text(json.dumps(meta))
    with ProcessPoolExecutor(n,initializer=init)as pool,gzip.open(d/'stats.gz','xt')as f:
        for i,(k,g)in enumerate(pool.map(assess,grid,chunksize=2),1):
            assert list(g)==names
            f.write(json.dumps([k,g],allow_nan=False,separators=(',',':'))+'\n')
            if not i%128:print(i,len(grid),flush=True)
    assert i==len(grid)
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':launch(int(sys.argv[1]),int(sys.argv[2]),sys.argv[3])
