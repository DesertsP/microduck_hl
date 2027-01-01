"""Previously known 50 transfer windows. Diagnostic replay after selection."""
from . import delivery as E,handoff as H
from .arena import *
def windows(d):
    from .support import Probe,simulate
    init()
    out={}
    for cfg in ['new','stock']:
        for j in [-.24,0.,.24]:
            f=Probe(log=True)
            v,y=simulate(cfg,j,'student',f)
            a=np.asarray(f.trace)[221:312]
            m=np.asarray(f.measures)
            assert np.array_equal(a[:,0],m[:,0])
            out[cfg+'_'+str(j)]=dict(trace=a.tolist(),feet=m.tolist(),results=v)
    with gzip.open(d/'windows.gz','xt') as f:json.dump(out,f,allow_nan=False)
def init():
    H.init()
    E.bind()
def one(item):
    case,prev=item
    cfg,t,j=case
    out={}
    for name in ('q12','joint','onnx','student'):
        v,y=H.p.run(name,H.L.r.pars[cfg],-166,push=(t,j))
        v['prefix']=hashlib.sha256(y[:367].tobytes()).hexdigest()
        if name!='student':assert prev[name]==v,(case,name)
        out[name]=v
    return case,out
def replay(workers):
    ref=json.loads((HERE/'handoff.json').read_bytes())
    assert ref['source']==sha(source())
    d=TMP/'repeat01';d.mkdir(exist_ok=False)
    (d/'plan.json').write_text(json.dumps(dict(model=MODEL,source=sha(E.payload()),parent=ref['source'],
        keys=[k for k,g in ref['rows']],reference=fingerprint(HERE/'handoff.json'))))
    with ProcessPoolExecutor(workers,initializer=init) as pool,gzip.open(d/'stats.gz','xt') as f:
        for i,row in enumerate(pool.map(one,ref['rows']),1):
            f.write(json.dumps(row,allow_nan=False)+'\n')
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'))))
    windows(d)
if __name__=='__main__':replay(int(sys.argv[1]))
