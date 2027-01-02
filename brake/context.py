"""Diagnostic only. Fit B-specific nuisance parameters, holding the body fixed.
All 13 final measured frames of B remain outside this objective. Never compare
these per-record fits to a shared-parameter forecast as if equally constrained."""
from .prefix import *
from . import process as check
bounds={'hull':(.45,1.12),'sole':(.55,1.45),'lag':(1.,5.),'gravity_delay':(0.,1.),'gyro_delay':(0.,1.),
        'servo':(0.,.35),'kservo':(0.,.25),'volt':(6.75,7.),'load':(0.,1.)}
def cost(a):
    y,rc=F.run(1,a,last=46)
    r=F.r;ref=r.real[r.T-len(y)+46:r.T+46]
    q=np.degrees(y[:,:14]-ref[:,:14]);ang=pitch(y)-pitch(ref);rate=y[:,18]-ref[:,18]
    v=[rms(q[50:]),rms(ang[50:-46]),rms(ang[-46:]),rms(rate[-46:]),rms(ang[-6:]),rms(rate[-6:]),
       rms(q[-6:,[2,3,4,11,12,13]]),rms(rate[-2:]),rms(ang[-2:]),abs(float(np.mean(rate[-3:])-np.mean(rate[-6:-3])))]
    return float(np.dot(v,[.19,.12,.39,1.,.5,2.,.1,4.,1.,3.])),v
def fit(tag,n):
    d=OUT/tag;d.mkdir(exist_ok=False)
    src=OUT/'prefix01/lock.json';base=json.loads(src.read_bytes())[0]
    rng=np.random.default_rng(363380)
    meta=dict(base=fingerprint(src),parent=sha(J.E.payload()),allowed=bounds,model=MODEL,hz=50,scale=1,filter=[.5,.7],
        horizon=13,driver=fingerprint(__file__),git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
    (d/'plan.json').write_text(json.dumps(meta))
    best=[];pooldata={};start=time.time()
    with ProcessPoolExecutor(n,initializer=F.init)as pool:
        for j in range(44):
            batch=[base] if not j else []
            for i in range(86):
                x=(base if not j or i%10==0 else best[int(rng.integers(5 if i%3 else 24))][0]).copy()
                s=rng.choice([.35,.12,.018,.003,.0006])*.25**(j/44)
                for k,(a,b)in bounds.items():
                    if not j or rng.random()<.42:
                        v=rng.uniform(a,b) if not j else np.clip(x[k]+rng.normal()*s*(b-a),a,b)
                        x[k]=round(float(v)) if k=='lag' else round(float(v),8)
                batch.append(x)
            rows=list(zip(batch,pool.map(cost,batch,chunksize=3)))
            with gzip.open(d/f'fit{j:02}.gz','xt')as f:json.dump(rows,f)
            for x,v in rows:pooldata[json.dumps(x,sort_keys=True)]=(x,v)
            best=sorted(pooldata.values(),key=lambda r:r[1][0])
            print(j,best[0][1][0],round(time.time()-start),flush=True)
    p=[x for x,v in best[:32]]
    for j in range(48):
        noise={k:rng.uniform(-.01,.01)*(b-a) for k,(a,b)in bounds.items()if k!='lag'}
        for sign in (-1,1):
            p.append(dict(p[0],**{k:float(np.clip(p[0][k]+sign*dx,*bounds[k]))for k,dx in noise.items()}))
    (d/'lock.json').write_text(json.dumps(p))
    C.prepare(True)
    assert np.isclose(cost(p[0])[0],best[0][1][0])
    with gzip.open(d/'stats.gz','xt')as f:
        for j,x in enumerate(p):
            assert all(v==base[k] for k,v in x.items() if k not in bounds)
            f.write(json.dumps(check.M.test(1,j,x),allow_nan=False)+'\n')
    (d/'end.json').write_text(json.dumps(dict(n=len(p),sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':fit('context01',int(sys.argv[1]))
