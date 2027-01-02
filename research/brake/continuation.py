"""Holdout-only supplementary windows: 30 s quiet and prompt new input."""
from .holdout import *
from sim.frozen_env import inputs

def make_keys(start,count,task):
    for seed in range(start,start+count):
        if task=='long':
            for w in [16,109]:
                for prior in [False,True]:
                    for lag,imu in [(3,0),(6,1)]:
                        yield seed,w,prior,'base','wood',0,False,lag,imu,0,0.
        else:
            for j,(route,v) in enumerate([(0,.16),(1,.09),(2,1.),(0,-.12)]):
                for at in [0,14]:
                    yield seed,39,False,'base',['wood','mat','patch'][seed%3],0,False,6,1,10*at+route,v
def init_extra(lock,task):
    global extra
    setup_locked(lock,'original')
    extra=1400 if task=='long' else 100
    sim=A.obj.seat.sim
    old=sim.reset
    def reset(*a,**kw):
        c=old(*a,**kw)
        c.lag,c.imu_lag=spec[7:9]
        return c
    sim.reset=reset
    original=D.lab.inputs
    def generate(seed,n,vx,noise):
        x,z=original(seed,n,vx,noise)
        a,_=inputs(seed,n+extra,vx,noise)
        a[:n]=x
        return a,z
    D.lab.inputs=generate
    def wrap(fn):
        def call(act,x,p):
            start=len(x)-extra-100
            if task=='next':
                frame,axis=divmod(spec[9],10)
                x[start+frame:start+frame+70,axis]=spec[10]
            y=fn(act,x,p)
            q=y[:,3:7]
            tilt=np.degrees(np.arccos(np.clip(1.-2.*(q[:,1]**2+q[:,2]**2),-1.,1.)))
            a=dict(tilt_peak=[round(float(tilt[start:stop].max()),3) for stop in [start+100,min(start+300,len(y)),len(y)]],
                prefix300=hashlib.sha256(y[:start+100].tobytes()).hexdigest(),
                drift=float(np.linalg.norm(y[-1,:2]-y[start,:2])))
            if task=='next':
                j=start+frame
                dx=y[j+70,:2]-y[j,:2]
                h=np.unwrap(np.arctan2(2*(q[:,0]*q[:,3]+q[:,1]*q[:,2]),1-2*(q[:,2]**2+q[:,3]**2)))
                forward=dx[0]*np.cos(h[j])+dx[1]*np.sin(h[j])
                lateral=dx[1]*np.cos(h[j])-dx[0]*np.sin(h[j])
                a['response']=float([forward,lateral,h[j+70]-h[j]][axis]*np.sign(spec[10]))
                a['first']=hashlib.sha256(y[j,50:64].tobytes()).hexdigest()
            seen.append(a)
            return y
        return call
    A.session=wrap(A.session);A.raw=wrap(A.raw)
def assess(key):
    global spec,seen
    spec=key;seen=[]
    k,g=action((key[:7],NAMES+['locked']))
    assert len(g)==len(seen)
    for a,b in zip(g.values(),seen):
        assert a['lag']==key[7]*5 and a['imu']==key[8]*20
        a.update(b)
    return key,g
def launch(task,count,n):
    lock=DIR/'freeze'
    keys=list(make_keys(15030000 if task=='long' else 15040000,count,task))
    d=OUT/('test_'+task);d.mkdir(exist_ok=False)
    meta=stamp(d.name,keys,lock,'original')
    meta.update(task=task,script=fingerprint(__file__))
    (d/'plan.json').write_text(json.dumps(meta))
    start=time.time()
    with ProcessPoolExecutor(n,initializer=init_extra,initargs=(lock,task)) as pool,gzip.open(d/'stats.gz','xt') as f:
        for i,row in enumerate(pool.map(assess,keys,chunksize=2),1):
            f.write(json.dumps(row,allow_nan=False)+'\n')
            if i%100==0:print(task,i,len(keys),round(time.time()-start),flush=True)
    (d/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(d/'stats.gz'),seconds=time.time()-start)))
if __name__=='__main__':launch(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]))
