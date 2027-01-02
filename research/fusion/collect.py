from advance import journey as j
from impulse import queries
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np,time
out=Path('runs/fusion')
def init():
    j.setup_world((j.FROZEN/'controller.c').read_text())
    queries.init_net()
def collect(job):
    c,k,tag=job
    assert 111000000<=c[0]<112000000
    a={}
    for actor in ('execution','test'):
        r,y,z,l,q,s=j.trial(job,actor,True)
        x=np.zeros((len(y),51),'f')
        x[:,:34]=y[:,16:50]
        x[1:,34:48]=y[:-1,50:64]
        x[:,48:]=s
        u=y[:,50:64].astype('f')
        label=queries.ask(x)
        a[actor]=np.column_stack((x,u,label))
        a[actor+'stats']=[r[t] for t in ('fall','stable','relapse','served','head_ns','sum_ns')]
    np.savez(out/f'{c[0]}_{c[-1]}_{tag}.npz',**a)
    return (a['executionstats'],a['teststats'],np.abs(a['execution'][:,51:65]-a['execution'][:,65:]).max())
if __name__=='__main__':
    jobs=[t for t in j.schedule(111000000) if t[-1] in ('live','again')]
    start=time.monotonic()
    with ProcessPoolExecutor(7,initializer=init) as p:
        for i,res in enumerate(p.map(collect,jobs)):
            if i%40==0:print(i,round(time.monotonic()-start,1),res,flush=True)
