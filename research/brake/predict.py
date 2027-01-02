"""Second calibration. Joint motion, delivered sensor residuals and early tendency.
Never condition on labels, contact truth or predictions after the fit window."""
from .plant import *
from . import process as U2
def sensor(y,p):
    z=y.copy()
    for s,name in [(slice(14,17),'gravity_delay'),(slice(17,20),'gyro_delay')]:
        z[1:,s]+=p.get(name,p['imu'])*(y[:-1,s]-y[1:,s])
    return z
def pitch(y):return np.degrees(np.arctan2(y[:,14],-y[:,16]))
def rms(a):return float(np.sqrt(np.mean(a*a)))
def assess(p):
    scores=[]
    for i,stop in enumerate([60,40]):
        y,f=F.run(i,p,last=stop)
        z=sensor(y,p)
        ref=F.r.real[F.r.T-(len(y)-stop):F.r.T+stop]
        a=pitch(z)-pitch(ref)
        b=z[:,18]-ref[:,18]
        q=np.degrees(z[:,:14]-ref[:,:14])
        delta=np.diff(q,axis=0)
        v=[rms(q[50:-stop]),rms(a[50:-stop]),rms(q[-stop:]),rms(a[-stop:]),rms(b[-stop:]),
           rms(a[-10:]),rms(b[-10:]),rms(delta[-stop:]),rms(q[-stop:,[2,3,4,11,12,13]])]
        scores.append(v)
    cost=np.asarray(scores)@np.array([.12,.18,.15,.32,.85,.7,2.5,.2,.08])
    return float(np.max(cost)+.7*np.min(cost)),scores
def perturb(rng,x,s):
    v=P.proposal(rng,x,s)
    # Preserve the timing mode between neighboring challengers most of the time.
    if rng.uniform()<.85:v['lag']=x['lag']
    for k in ['imu','lag']:v[k]=int(v[k])
    return v
def train(tag,n):
    d=OUT/tag;d.mkdir(exist_ok=False)
    anchor=OUT/'dual01/lock.json'
    seedbank=json.loads(anchor.read_bytes())[:32]+json.loads((HERE/'balance/phasefit01/lock.json').read_bytes())[:64]
    rng=np.random.default_rng(127840)
    info=dict(driver=fingerprint(__file__),prefix=[60,40],parent=fingerprint(anchor),seed=127840,scale=1,hz=50,
        filter=[.5,.7],model=MODEL,base=sha(J.E.payload()),git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
    (d/'plan.json').write_text(json.dumps(info))
    start=time.time();cache={}
    with ProcessPoolExecutor(n,initializer=F.init) as pool:
        for g in range(32):
            batch=seedbank if not g else []
            if g:
                for j in range(96):
                    x=leaders[int(rng.integers(min(len(leaders),4 if j%3 else 16)))][0]
                    s=rng.choice([.45,.25,.1,.03,.01,.003])*(.25**(g/32))
                    if j%5==0:
                        b=dict(x)
                        z=perturb(rng,x,s)
                        keys=[k for k in x if k!='fir']
                        for k in rng.choice(keys,3):b[k]=z[k]
                    else:b=perturb(rng,x,s)
                    batch.append(b)
            fits=list(zip(batch,pool.map(assess,batch,chunksize=3)))
            with gzip.open(d/f'fit{g:02}.gz','xt') as h:json.dump(fits,h,allow_nan=False)
            for x,m in fits:cache[json.dumps(x,sort_keys=True)]=(x,m)
            leaders=sorted(cache.values(),key=lambda v:v[1][0])
            print(g,round(leaders[0][1][0],4),round(time.time()-start),flush=True)
    keep=[]
    for x,_ in leaders:
        if all(sum(((x[k]-a[k])/F.radius[k])**2 for k in F.radius if k!='imu')>.001 for a in keep):keep.append(x)
        if len(keep)==32:break
    assert len(keep)==32
    (d/'lock.json').write_text(json.dumps(keep+[seedbank[0],F.prior]))
    C.prepare(True)
    assert np.isclose(assess(keep[0])[0],leaders[0][1][0])
    with gzip.open(d/'stats.gz','xt') as h:
        for j,a in enumerate(json.loads((d/'lock.json').read_bytes())):
            for i in [0,1]:
                h.write(json.dumps(U.one((j,i,a)),allow_nan=False)+'\n')
    (d/'end.json').write_text(json.dumps(dict(n=68,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':train(sys.argv[1],int(sys.argv[2]))
