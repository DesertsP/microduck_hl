"""Two historical initializations. Predict from the sit command without applied force."""
from . import handoff as H,calibrate as C
from .handoff import L,p
from .arena import *
r=L.r
standard_act=L.original
def act(h,t,y,speed,u):
    # Second event had a 39-frame latch; the lab helper already handles 16.
    if -wait<=t<0:return u.copy(),0
    return standard_act(h,t,y,speed,u)
def initialize():
    global scenes
    H.init()
    x1,b1=r.x,r.b
    r.gap.read=C.second
    x2,b2=r.gap.setup()
    r.chair(b2.sim)
    scenes=[(x1,b1,7628,16),(x2,b2,7425,39)]
    L.original=act
def use(i):
    global wait
    r.x,r.b,r.T,wait=scenes[i]
    r.s=r.b.sim
    L.teacher_start=-100-wait
    r.real=np.column_stack([r.x['q'],r.x['g'],r.x['gyro']])
    L.select('q12')
    # No real observation after initialization is allowed in a closed prediction.
    def prime(t):
        assert t==-150-wait
        return np.zeros(4096),np.zeros(14),np.empty((0,14))
    r.prime=prime
def parity(i):
    use(i)
    start=-150-wait
    h=np.zeros(4096);u=np.zeros(14)
    errors=[]
    end=91 if i==0 else 200
    for t in range(start,end):
        u,rc=L.act(h,t,r.real[r.T+t],r.x['w'][r.T+t],u)
        if rc:break
        errors.append(float(abs(u+r.home-r.x['u'][r.T+t]).max()))
    return len(errors),max(errors),int(np.argmax(errors))+start
def one(case):
    i,index,par,mode,fr,imu=case;use(i)
    start=-150-wait
    out={}
    for actor in ['q12','joint','onnx']:
        v,y=p.run(actor,par,start,fr,imu,mode)
        if actor=='q12':
            end=91 if not i else 59
            yy=y[-start:-start+end]
            ref=r.real[r.T:r.T+end]
            def pitch(q):return np.degrees(np.arctan2(q[:,14],-q[:,16]))
            def rms(z):return round(float(np.sqrt(np.mean(z*z))),4)
            a=pitch(yy)
            v.update(q_err=rms(np.degrees(yy[:,:14]-ref[:,:14])),rate_err=rms(yy[:,18]-ref[:,18]),
                 pitch_err=rms(a-pitch(ref)),lowest=round(float(a.min()),3),lowest_t=int(a.argmin()),
                 signs=[round(float(x),3) for x in a[::10]])
        out[actor]=v
    return (i,index,mode,fr,imu),out
def cases(pars):
    for idx,par in enumerate(pars):
        for i in [0,1]:
            yield (i,idx,par,'diff',.8,0)
            for fr in [.55,.8,1.05]:
                for mode in ['native','zero','diff']:
                    for imu in [0,1]:
                        if (fr,mode,imu)==(.8,'diff',0):continue
                        yield (i,idx,par,mode,fr,imu)
if __name__=='__main__':
    lock=TMP/'plant02/locked.json'
    params=json.loads(lock.read_text())['params']
    dest=TMP/sys.argv[1];dest.mkdir(exist_ok=False)
    initialize()
    checks=[parity(i) for i in [0,1]]
    print('target replay',checks,flush=True)
    (dest/'audit.json').write_text(json.dumps(dict(lock=fingerprint(lock),checks=checks)))
    if len(sys.argv)>2:
        with ProcessPoolExecutor(int(sys.argv[2]),initializer=initialize) as pool,gzip.open(dest/'rows.gz','xt') as f:
            for j,row in enumerate(pool.map(one,cases(params),chunksize=2)):
                f.write(json.dumps(row,allow_nan=False)+'\n')
                if j%100==0:print(j,flush=True)
        (dest/'end.json').write_text(json.dumps(dict(n=j+1,sha=fingerprint(dest/'rows.gz'))))
