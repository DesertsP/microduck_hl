"""No-prior-walk long-window interface contrast with matched sit prehistory."""
from .holdout import *
from . import compat as X,continuation as T
def init():
    # Load the frozen pair in separate DLLs with no supervisor integration.
    with patch.object(T,'setup_locked',lambda lock,profile:X.setup()):
        T.init_extra(None,'long')
    sim=A.obj.seat.sim
    # T supplies 1,400 additional frames. Compare the entire prefix before walk.
    def wrap(fn):
        def capture(*args):
            y=fn(*args)
            hist.append(hashlib.sha256(y[:-1500].tobytes()).hexdigest())
            return y
        return capture
    A.raw=wrap(A.raw);A.session=wrap(A.session)
def assess(k):
    global hist
    T.seen=[];hist=[];T.spec=k
    names=NAMES+['locked']
    _,g=D.one((k[:7],names))
    with patch.object(A.obj,'default',X.adv.candidate),patch.object(H,'orig',X.adv.candidate),patch.object(H.lib,'candidate',X.adv.candidate):
        for n,src in [('teacher_joint','onnx'),('student','student'),('locked','locked')]:
            g[n+'_advance']=H.execute(k[:7],src)
            assert hist[-1]==hist[names.index(n)]
    assert len(T.seen)==len(hist)==len(g)
    for a,b in zip(g.values(),T.seen):
        assert a['lag']==k[7]*5 and a['imu']==k[8]*20
        a.update(b)
    return summary(k,g)
def launch(n,count):
    sys.path.insert(0,str(DIR.parent))
    d=OUT/'compat_long01'
    if d.exists():assert not any(d.iterdir())
    else:d.mkdir()
    keys=[k for k in T.make_keys(15220000,count,'long')if not k[2]]
    meta=stamp(d.name,keys,DIR/'freeze','original')
    meta.update(advance=X.inspect()[1],revision=X.REV,script=fingerprint(__file__),names=NAMES+['locked','teacher_joint_advance','student_advance','locked_advance'])
    (d/'plan.json').write_text(json.dumps(meta))
    with ProcessPoolExecutor(n,initializer=init)as pool,gzip.open(d/'stats.gz','xt')as f:
        for i,(k,g)in enumerate(pool.map(assess,keys,chunksize=2),1):
            assert list(g)==meta['names']
            f.write(json.dumps([k,g],allow_nan=False,separators=(',',':'))+'\n')
            if not i%64:print(i,len(keys),flush=True)
    assert i==len(keys)
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':launch(int(sys.argv[1]),int(sys.argv[2]))
