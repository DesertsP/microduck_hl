"""Collect only development rollouts. Store simulated observations in ignored cache."""
from .teacher import *
from .compare import nn
from concurrent.futures import ProcessPoolExecutor
CACHE=ROOT/'runs'/'seat_teacher'
def sample(item):
    key,prior=item
    obj=b.bench
    original=obj.run
    data=[]
    def capture(*a,**kw):
        v,y=original(*a,**kw)
        data.append(y)
        return v,y
    with patch.object(obj,'run',capture):
        _,v=one(key)
    assert v['trajectory']==prior['trajectory']
    y=data[0]
    if v['rise_calls']!=200 or v['fall']:return None
    start=v['rise_start']
    t=np.arange(v['pre_length']+50,start+200+int(key[3] in ('combo','drop')))
    if key[3] in ('combo','drop'):t=t[t!=start+22]
    # Controller clock ignores lost samples. Negative indices denote sitting.
    j=np.arange(len(t))-len(t)+200
    j[j<0]=np.minimum(99,np.arange(sum(j<0)))-100
    return np.column_stack([j,y[t,16:50],y[t-1,50:64],y[t,50:64]]).astype('f')
if __name__=='__main__':
    CACHE.mkdir(parents=True,exist_ok=True)
    p,rows=nn('nndev')
    assert {k[0] for k,v in rows}==set(range(9950000,9950016))
    with ProcessPoolExecutor(8,initializer=init,initargs=('unified',)) as pool:
        data=[y for y in pool.map(sample,rows) if y is not None]
    stack=np.concatenate(data)
    np.savez(CACHE/'examples.npz',xy=stack)
    print(len(data),stack.shape)
    for j in [-100,-90,-75,-50,-1,0,3,7,10,14,20,25,35,50,80,140,199]:
        z=stack[stack[:,0]==j,1:]
        print(j,np.median(z[:,[3,1,8,9,10,50,51,52,53]],axis=0).round(3))
