"""Generate supervised samples on development histories, with matching actuator limits."""
from . import rescue as r,bench as b
from .rescue import *
def start():
    r.setup_teacher()
    b.params={'stock':[0]*6,'parent':[.05,-.07,-.19,0,9,2],'teacher':[0,-.07,-.19,0,9,2]}
def example(item):
    k,g,a=item
    outputs=[]
    step=b.bench.run
    def run(*args,**kw):
        v,y=step(*args,**kw)
        outputs.append(y)
        return v,y
    with patch.object(b.bench,'run',run):
        _,got=b.work(k)
    assert got['stock']['trajectory']==g['stock']['trajectory']
    j=got['teacher']['rise_start']
    ys=[]
    for y in outputs[1:]:
        idx=np.arange(j,j+200+int(k[3] in ('drop','combo')))
        if k[3] in ('drop','combo'):idx=idx[idx!=j+22]
        ys.append(np.column_stack([y[idx,16:50],y[idx-1,50:64],y[idx,50:64]]))
    return k,{m:[int(v['fall']),int(effect(v)),int(v['refused'])] for m,v in {**got,'ONNX':a}.items()},np.array(ys,dtype='f')
def keys():
    for c,n in [('together','nndev'),('brake','nnconfirm')]:
        p,g=read(c);q,a=nn(n)
        assert p['keys']==q['keys']
        for (k,y),(l,v) in zip(g,a):yield k,y,v
if __name__=='__main__':
    rows=list(keys())
    with ProcessPoolExecutor(9,initializer=start) as pool:
        results=list(pool.map(example,rows))
    print({m:np.sum([g[m] for k,g,y in results],axis=0).tolist() for m in results[0][1]})
    CACHE.mkdir(parents=True,exist_ok=True)
    np.savez(CACHE/'guard.npz',x=np.array([y for k,g,y in results]))
    (HERE/'guarded.json').open('x').write(json.dumps([(k,g) for k,g,y in results]))
