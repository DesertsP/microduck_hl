from .stop5 import *
from . import bench as b
from .score3 import verify
def capture(item):
    k,g=item
    result=[]
    original=b.bench.run
    def run(*a,**kw):
        v,y=original(*a,**kw)
        result.append(y)
        return v,y
    with patch.object(b.bench,'run',run):
        a=b.work(k)[1]['stock']
    assert a['trajectory']==g['parent']['trajectory']
    z=result[0]
    start=a['rise_start']
    idx=np.arange(start,start+200+int(k[3] in ('combo','drop')))
    if k[3] in ('combo','drop'):idx=idx[idx!=start+22]
    return z[idx].astype('f')
if __name__=='__main__':
    rows=verify('stop7')
    with ProcessPoolExecutor(15,initializer=b.init,initargs=((HERE/'stop7/assist.c').read_text(),{'stock':[0,0,0,0,0,-1]},'unified')) as pool:
        traces=np.array(list(pool.map(capture,rows)))
    CACHE.mkdir(parents=True,exist_ok=True)
    np.savez(CACHE/'v4train.npz',y=traces)
    print(traces.shape)
