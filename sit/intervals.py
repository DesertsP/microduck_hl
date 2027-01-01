"""Paired machine bootstrap. Units are percentage points, candidate minus comparator."""
from .north import *
import numpy as np
def intervals(net,code):
    p,x=nn(net)
    q,y=read(code)
    assert p['keys']==q['keys'] and p['walk_parent']==q['walk_parent']
    machines=sorted({k[0] for k,g in y})
    for reference in ('ONNX','stock'):
        z=np.zeros((len(machines),3))
        for (k,a),(key,g) in zip(x,y):
            assert k==key
            v=g['candidate']
            r=a if reference=='ONNX' else g[reference]
            z[machines.index(k[0])]+=[int(v['fall'])-int(r['fall']),int(effect(v))-int(effect(r)),1]
        assert np.all(z[:,2]==28)
        rng=np.random.default_rng(1279)
        d=z[:,:2]/28*100
        boot=d[rng.integers(len(z),size=(20000,len(z)))].mean(axis=1)
        print(reference,'fall/completion',d.mean(0).round(3),'95%',np.percentile(boot,[2.5,97.5],axis=0).round(3))
if __name__=='__main__':intervals(*sys.argv[1:]) if len(sys.argv)>1 else intervals('nntrial','trial')
