from rr.controller import host, HERE
from concurrent.futures import ProcessPoolExecutor
import numpy as np,json
def init():
    global h
    h=host.Harness(host.q09_monitor(),[0]*12)
def job(c):
    r,y=h.run(c,'code')
    j=r['rise_start']
    x=y[j:j+151,16:50]
    if c[4] in ('drop','combo'):x=np.delete(x,22,0)
    return r,x[:32]
if __name__=='__main__':
    cases=list(host.schedule(9760000,200,'rise'))+list(host.schedule(9760200,200,'rise'))
    with ProcessPoolExecutor(10,initializer=init) as p:
        r,x=zip(*p.map(job,cases,chunksize=4))
    np.savez('runs/more.npz',obs=np.stack(x),items=json.dumps(list(zip(cases,r))))
    print(len(r),sum(a['fall'] for a in r))


