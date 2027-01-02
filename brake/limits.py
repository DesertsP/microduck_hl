"""Inspect request vs protected targets after the walk callback changes.
Only matched diagnostic replays of the locked and ONNX baselines. No tuning."""
from .compat import *
def work(item):
    k,ref=item
    traces=[]
    def hook(fn):
        def wrap(*args):
            y=fn(*args)
            traces.append(y[-300:].copy())
            return y
        return wrap
    with patch.object(A,'raw',hook(A.raw)),patch.object(A,'session',hook(A.session)):
        _,g=test(k)
    assert g==ref and len(traces)==9
    out={}
    for name,y in zip(g,traces):
        delta=abs(y[:,64:78]-y[:,78:92])
        i,j=np.unravel_index(int(np.argmax(delta)),delta.shape)
        ts=np.flatnonzero((delta>1.e-7).any(axis=1))
        byaxis=np.sum(delta>1.e-7,axis=0)
        out[name]=dict(t0=int(ts[0])if len(ts)else None,frames=len(ts),axis=byaxis.tolist(),peak=float(delta[i,j]),at=int(i),id=int(j))
    assert out['locked_advance']['t0']>=200
    return k,out
def launch():
    sys.path.insert(0,str(DIR.parent))
    records=[(k,g)for k,g in read('compat03',OUT)if 'limit'in g['locked_advance']['hard']]
    d=OUT/'limit01';d.mkdir(exist_ok=False)
    (d/'plan.json').write_text(json.dumps(dict(parent=fingerprint(OUT/'compat03/stats.gz'),driver=fingerprint(__file__),n=len(records))))
    with ProcessPoolExecutor(3,initializer=setup)as pool,gzip.open(d/'stats.gz','xt')as f:
        for k,g in pool.map(work,records):f.write(json.dumps([k,g],allow_nan=False)+'\n')
    (d/'end.json').write_text(json.dumps(dict(n=len(records),sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':launch()
