"""Prospective suffix within known histories, conditioned only on longer prefixes.
No fall labels, pushed forces or future states during forward integration."""
from .predict import *
from . import predict as X
def loss(a):
    detail=[]
    for i,cut in enumerate([68,46]):
        y,rc=F.run(i,a,last=cut)
        r=F.r
        z=sensor(y,a)
        ref=r.real[r.T-len(z)+cut:r.T+cut]
        q=np.degrees(z[:,:14]-ref[:,:14])
        ang=pitch(z)-pitch(ref)
        rate=z[:,18]-ref[:,18]
        detail.append([rms(q[50:]),rms(ang[50:-cut]),rms(ang[-cut:]),rms(rate[-cut:]),
            rms(ang[-7:]),rms(rate[-7:]),rms(q[-7:,[2,3,4,11,12,13]]),
            abs(float(np.mean(rate[-3:]))),abs(float(np.mean(ang[-3:])))])
    z=np.array(detail)@np.array([.2,.12,.4,.65,.62,2.,.16,2.,.36])
    return float(z.max()+.8*z.min()),detail
def propose(rng,x,s,idx):
    z=perturb(rng,x,s)
    if idx%3==1:
        fields=[k for k in x if k not in ['fir','imu','blend','lag']]
        v=dict(x)
        for k in rng.choice(fields,2,replace=False):v[k]=z[k]
        return v
    if idx%3==2:
        # Continuous joint / sensor update with a common causal timing model.
        z.update(lag=x['lag'],imu=x['imu'])
    return z
def run(tag,n,gens):
    d=OUT/tag;d.mkdir(exist_ok=False)
    rng=np.random.default_rng(134772)
    # Every prefix lock participates, irrespective of its previously observed outcome.
    paths=[OUT/'dual03/lock.json',OUT/'dual01/lock.json',HERE/'balance/phasefit01/lock.json']
    init=[p for path in paths for p in json.loads(path.read_bytes())[:32]]
    (d/'plan.json').write_text(json.dumps(dict(model=MODEL,hz=50,scale=1,filter=[.5,.7],source=sha(J.E.payload()),driver=fingerprint(__file__),
        prefixes=[68,46],withheld=[23,13],inputs=[fingerprint(v)for v in paths],gens=gens,git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())))
    pooldata={};start=time.time()
    with ProcessPoolExecutor(n,initializer=F.init)as pool:
        for g in range(gens):
            if not g:batch=init
            else:
                batch=[]
                for j in range(92):
                    x=best[int(rng.integers(6 if j%4 else 26))][0]
                    s=rng.choice([.15,.035,.01,.003,.0009,.0003])*(.28**(g/gens))
                    batch.append(propose(rng,x,s,j))
            values=list(zip(batch,pool.map(loss,batch,chunksize=2)))
            with gzip.open(d/f'fit{g:02}.gz','xt')as f:json.dump(values,f,allow_nan=False)
            for p,v in values:pooldata[json.dumps(p,sort_keys=True)]=(p,v)
            best=sorted(pooldata.values(),key=lambda v:v[1][0])
            print(tag,g,round(best[0][1][0],5),round(time.time()-start),flush=True)
    picks=[]
    for a,v in best:
        if all(sum(((a[k]-b[k])/F.radius[k])**2 for k in F.radius if k!='imu')>1.e-5 for b in picks):picks.append(a)
        if len(picks)==32:break
    assert len(picks)==32
    (d/'lock.json').write_text(json.dumps(picks+[init[0],F.prior]))
    C.prepare(True)
    assert np.isclose(loss(picks[0])[0],best[0][1][0])
    with gzip.open(d/'stats.gz','xt')as f:
        for j,p in enumerate(json.loads((d/'lock.json').read_bytes())):
            for i in [0,1]:f.write(json.dumps(U.one((j,i,p)),allow_nan=False)+'\n')
    (d/'end.json').write_text(json.dumps(dict(n=68,sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':run(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]))
