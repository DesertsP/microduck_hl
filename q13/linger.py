"""Extend the two fixed timing groups through 30 s of quiet walking after rise."""
from .arena import *
from . import latewood as L,arena as A,panel as D,delivery as E
from sim.frozen_env import inputs
def init():
    L.init()
    old=D.lab.inputs
    def extend(seed,n,vx,noise):
        x,z=old(seed,n,vx,noise)
        longer,_=inputs(seed,len(x)+1200,vx,noise)
        longer[:len(x)]=x
        return longer,z
    D.lab.inputs=extend
    def wrap(fn):
        def check(*args):
            a=fn(*args)
            refs.append(hashlib.sha256(a[:-1200].tobytes()).hexdigest())
            return a
        return check
    A.raw=wrap(A.raw)
    A.session=wrap(A.session)
def trial(job):
    global refs
    refs=[]
    key,target=job
    k,g=L.one(key)
    assert refs==target,key
    g['student'].pop('prefix300')
    return k,g
def run(n):
    d=TMP/'linger01';d.mkdir(exist_ok=False)
    jobs=[(k,[v['hash'] for v in g.values()]) for k,g in read('latewood01') if k[0]!=12900239]
    assert len(jobs)==1024
    (d/'plan.json').write_text(json.dumps(dict(observe_seconds=30,keys=[k for k,v in jobs],source=sha(E.payload()),
       parent=fingerprint(TMP/'latewood01/stats.gz'),model=MODEL,hz=50,scale=1,filter=[.5,.7],script=fingerprint(__file__))))
    with ProcessPoolExecutor(n,initializer=init) as pool,gzip.open(d/'stats.gz','xt') as f:
        for i,row in enumerate(pool.map(trial,jobs,chunksize=2),1):
            f.write(json.dumps(row,allow_nan=False)+'\n')
            if i%200==0:print(i,flush=True)
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':run(int(sys.argv[1]))
