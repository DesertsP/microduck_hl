"""Measure the C callback plus ctypes overhead on a desktop, not the target board."""
from .suite import *
def profile(src,name,group='dress',limit=28):
    rows=read(group)
    rng=np.random.default_rng(681)
    lab=Lab(walk=False,source=src)
    fn=lab.dll.candidate
    fn.argtypes=[ct.c_void_p]*4;fn.restype=ct.c_int
    samples={'parent_only':[],'corrective':[],'protect':[],'no_write':[]}
    ids=[]
    for ix in rng.permutation(len(rows)):
        c,r=rows[ix]
        if not r['full_test']['trigger'] or not r['full_test']['fall']:continue
        y,z,log,s,x,seg,off=lab.simulate(c,'test')
        assert sha(y.tobytes())==r['full_test']['hash']
        ids.append(c)
        o=np.zeros((len(y),61));o[:,:34]=y[:,16:50];o[1:,34:48]=y[:-1,50:64];o[:,48:51]=x[:,:3].astype('f')
        for j in range(3):
            a=np.zeros(4096);v=np.zeros(14)
            par=lab.rt.params.ctypes.data;state=a.ctypes.data;out=v.ctypes.data
            for t in range(len(o)):
                obs=o[t].ctypes.data;u,k=a[3300],a[3301]
                tic=time.perf_counter_ns()
                rc=fn(par,state,obs,out)
                dt=(time.perf_counter_ns()-tic)*.001
                key='no_write' if rc else 'protect' if k<a[3301] else 'corrective' if u<a[3300] else 'parent_only'
                if not rc:assert np.array_equal(v.astype('f'),y[t,50:64]),(t,c)
                else:assert int(y[t,15])&16
                if j:samples[key].append(dt)
        if len(ids)>=limit:break
    result={k:dict(n=len(v),us=np.percentile(v,[50,95,99,100]).round(3).tolist()) for k,v in samples.items() if v}
    print(result)
    (OUT/name).write_text(dump(dict(source=sha(src.encode()),cases=ids,replay=result)))
if __name__=='__main__':
    from .seal import selected
    profile(selected(),'latency.json')

