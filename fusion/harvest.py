"""Relabel states visited in student recovery, with raw-action history."""
from .lab import *
from .collect import queries
def begin():
    import os
    os.environ['FUSION_SAMPLE']='1'
    init()
    j.lab.dll.record_flow.argtypes=[ct.c_void_p]
    j.lab.dll.record_flow.restype=None
    queries.init_net()
def harvest(v):
    i,job,seatjob=v
    k=initial.copy()
    k[27]=i%2
    setp(k)
    exact=np.zeros((1200,51),'d')
    j.lab.dll.record_flow(exact.ctypes.data)
    r,y,z,l,q,s=j.trial(job,'test',True)
    a=np.empty((0,79),'f')
    j.lab.dll.record_flow(None)
    x=exact[np.linalg.norm(exact[:,3:6],axis=1)>.5].astype('f')
    if len(x):
        a=np.column_stack([x,np.zeros((len(x),14)),queries.ask(x)]).astype('f')
    teacher,t=chair(seatjob,k,'onnx',True)
    student,c=chair(seatjob,k,'new',True)
    start=150+seatjob[1]
    it=slice(start+30,start+200)
    pair=np.stack([t[it],c[it]]).astype('f')
    return a,pair,[teacher['fall'],student['fall'],teacher['done'],student['done']]
if __name__=='__main__':
    sys.path.insert(0,str(root.parent))
    jobs=cohort(111080000,336)[:336]+cohort(111090000,336)[:336]
    sj=list(b.C.disturbances(111600000,56))
    with ProcessPoolExecutor(9,initializer=begin) as pool:
        data=list(pool.map(harvest,[(i,t,u) for i,(t,u) in enumerate(zip(jobs,sj))]))
    rows,pairs,labels=zip(*data)
    np.savez(out/'exact.npz',x=np.vstack(rows),seat=np.stack(pairs),labels=np.array(labels))
    print(np.vstack(rows).shape,np.sum(labels,0),flush=True)
    from .fit import fit,backend
    cp=backend()
    d=np.vstack([np.load(out/'samples.npy'),np.vstack(rows)])
    fit(d,640,cp,'exact.bin')
