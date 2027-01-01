"""Closed-loop dual-prefix calibration. No fall, timing or direction objective."""
from q13 import phasefit as P,cross as C,uncertainty as U,fit_down as F
from .cases import *
def fitness(a):
    err=[]
    for i in [0,1]:
        # Last 0.8 s of A and 0.36 s of B withheld. No post-initial injection.
        stop=[50,40][i]
        y,rc=F.run(i,a,last=stop)
        r=F.r
        ref=r.real[r.T-(len(y)-stop):r.T+stop]
        diff=y-ref
        def pitch(z):return np.degrees(np.arctan2(z[:,14],-z[:,16]))
        dp=pitch(y)-pitch(ref)
        def rms(z):return float(np.sqrt(np.mean(z*z)))
        def cost(sl):
            z=diff[sl]
            return [rms(np.degrees(z[:,:14])),rms(dp[sl]),rms(z[:,18]),rms(np.degrees(z[:,[3,12]]))]
        err.append([cost(slice(50,-stop)),cost(slice(-stop,-15)),cost(slice(-15,None))])
    score=(np.asarray(err)@np.array([.22,.55,1.5,.083])@np.array([.35,1.,1.2])).tolist()
    return max(score)+.45*min(score),err
def run(tag,n):
    d=OUT/tag;d.mkdir(exist_ok=False)
    anchors=json.load(open(HERE/'balance/phasefit01/lock.json'))
    rng=np.random.default_rng(1984112)
    meta=dict(teacher=MODEL,base=sha(J.E.payload()),script=fingerprint(__file__),engine=fingerprint(F.__file__),
     hz=50,filter=[.5,.7],scale=1,fit_frames=[50,40],start='before sit',git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
    (d/'plan.json').write_text(json.dumps(meta))
    start=time.time()
    seeds=anchors+list(P.Q.bounded(x) for x in U.make(12))
    best=[]
    with ProcessPoolExecutor(n,initializer=F.init) as pool:
        for g in range(18):
            proposals=seeds if not g else [P.proposal(rng,best[int(rng.integers(15))][0],.51*.07**(g/17.))for _ in range(90)]
            rows=list(zip(proposals,pool.map(fitness,proposals,chunksize=3)))
            with gzip.open(d/f'fit{g:02}.gz','xt') as f:json.dump(rows,f,allow_nan=False)
            best.extend(rows);best.sort(key=lambda pair:pair[1][0])
            print(tag,g,round(best[0][1][0],4),round(time.time()-start),flush=True)
    keep=[]
    for a,score in best:
        if all(sum(((a[k]-b[k])/F.radius[k])**2 for k in F.radius if k!='imu')>.065 for b in keep):keep.append(a)
        if len(keep)==32:break
    (d/'lock.json').write_text(json.dumps(keep+[anchors[0],F.prior]))
    C.prepare(True)
    assert np.allclose(fitness(keep[0])[0],best[0][1][0],atol=1e-6)
    with gzip.open(d/'stats.gz','xt') as h:
        for j,a in enumerate(json.load(open(d/'lock.json'))):
            for i in [0,1]:
                h.write(json.dumps(U.one((j,i,a)),allow_nan=False)+'\n')
    (d/'end.json').write_text(json.dumps(dict(n=(j+1)*2,sha=fingerprint(d/'stats.gz'),lock=fingerprint(d/'lock.json'))))
if __name__=='__main__':run(sys.argv[1],int(sys.argv[2]))
