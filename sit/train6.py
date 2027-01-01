from .switch6 import *
def start():
    setup()
    b.params={k:v for k,v in b.params.items() if k in ('stock','parent','0','20')}
def sample(item):
    key,g=item
    outputs=[]
    original=b.bench.run
    def wrap(*a,**kw):
        v,y=original(*a,**kw)
        outputs.append(y)
        return v,y
    with patch.object(b.bench,'run',wrap):_,a=b.work(key)
    for n,ref in [('parent','m1-1'),('stock','stock')]:assert a[n]['trajectory']==g[ref]['trajectory']
    j=a['parent']['rise_start']
    idx=np.arange(j,j+101)
    if key[3] in ('drop','combo'):idx=idx[idx!=j+22]
    idx=idx[:100]
    assert np.array_equal(outputs[1][:j+20],outputs[3][:j+20])
    return np.array([np.column_stack([y[idx,16:50],y[idx-1,50:64],y[idx,50:64]]) for y in outputs[1:]],dtype='f'),{n:[int(v['fall']),int(effect(v))] for n,v in {**a,'ONNX':g['ONNX']}.items()}
if __name__=='__main__':
    data=verify('dev5')
    with ProcessPoolExecutor(16,initializer=start) as pool:
        results=[]
        for i,v in enumerate(pool.map(sample,data)):
            results.append(v)
            if i%256==255:print(i+1,flush=True)
    np.savez(CACHE/'teach6.npz',x=np.array([v for v,g in results]))
    rows=[(k,g) for (k,_),(_,g) in zip(data,results)]
    (HERE/'train6.json').open('x').write(json.dumps(rows))
    print({n:np.sum([g[n] for k,g in rows],axis=0) for n in rows[0][1]})
