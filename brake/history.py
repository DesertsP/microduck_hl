"""Replay the locked controller and both teacher handoffs on historical plants.
Nothing about this conditional replay is an additional independent test."""
import inspect
from .holdout import *
from . import process as P
F=P.F
def init():
    P.C.prepare(True)
    info,body=resolve(DIR/'freeze')
    lib=ct.CDLL(str(S.native.compile_text('brhist',H.code(info['params'],body))))
    lib.duck_action.argtypes=[ct.c_void_p]*4+[ct.c_int]*2
    lib.candidate.argtypes=[ct.c_void_p]*4
    lib.brake_transfer.argtypes=[ct.c_void_p]*2
    F.L.models.update(locked=lib,teacher_joint=F.L.models['joint'])
    P.C.actors+=['teacher_joint','locked']
    src=inspect.getsource(F.run)
    target='                o=np.r_['
    assert src.count(target)==1 and src.count('L.select(actor)')==1
    src=src.replace('L.select(actor)',"L.select('onnx' if actor=='teacher_joint' else actor)")
    src=src.replace(target,"                if t==200 and actor=='locked':L.models[actor].brake_transfer(h.ctypes.data,walk.ctypes.data)\n"+target)
    exec(src,F.__dict__)
def run(parent,tag,n):
    d=OUT/tag;d.mkdir(exist_ok=False)
    info,_=resolve(DIR/'freeze')
    plan=json.loads((OUT/parent/'plan.json').read_bytes())
    cases=plan['cases']
    rows=read(parent,OUT)
    assert len(rows)==2*len(cases)
    meta=dict(parent=parent,parent_sha=fingerprint(OUT/parent/'stats.gz'),model=MODEL,hz=50,scale=1,filter=[.5,.7],
        source=info['source'],driver=fingerprint(__file__),engine=fingerprint(F.__file__),git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
    (d/'plan.json').write_text(json.dumps(meta))
    jobs=[(i,j,p)for j,p in cases for i in [0,1]]
    with ProcessPoolExecutor(n,initializer=init)as pool,gzip.open(d/'stats.gz','xt')as f:
        for t,(key,g)in enumerate(pool.map(P.one,jobs,chunksize=2)):
            old,ref=rows[t]
            assert key==old and all(g[a]==v for a,v in ref.items())
            f.write(json.dumps([key,g],allow_nan=False)+'\n')
            if not t%50:print(tag,t,flush=True)
    assert t+1==len(rows)
    (d/'end.json').write_text(json.dumps(dict(n=t+1,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':run(sys.argv[1],sys.argv[2],int(sys.argv[3]))
