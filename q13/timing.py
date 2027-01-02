"""Retrospective mechanistic calibration using A only through 0.58 s.
No late states, impulses, event direction, or fall objective. B never in loss.
"""
from . import fit_down as F,uncertainty as U,cross as C
from .arena import *
def evaluate(par,event=0):
    r=F.r
    F.N.use(event)
    length=150+F.N.wait
    ref=r.real[r.T-length:r.T+30]
    def pitch(x):return np.degrees(np.arctan2(x[:,14],-x[:,16]))
    def score(y):
        def rms(z):return float(np.sqrt(np.mean(z*z)))
        return [rms(np.degrees(y[:,:14]-ref[:,:14])[length:]),rms((pitch(y)-pitch(ref))[length:]),
              rms((y[:,18]-ref[:,18])[length:]),rms((pitch(y)-pitch(ref))[50:length]),
              rms(np.degrees(y[:,:14]-ref[:,:14])[50:length])]
    y,f=F.run(event,par,last=30)
    a=score(y)
    original=F.L.act
    def replay(h,t,*args):
        if t<0:return original(h,t,*args)
        return r.x['u'][r.T+t]-r.home,0
    with patch.object(F.L,'act',replay):z,_=F.run(event,par,last=30)
    b=score(z)
    # Early state error only; issued checks short-horizon plant consistency.
    value=np.dot(a,[.32,.35,1.1,.35,.35])+np.dot(b[:3],[.4,.3,1.2])
    return float(value),a,b
def propose(rng,t,s):
    v=F.sample(rng,t,s)
    v['fir']=json.load(open(HERE/'balance/velocity01/plan.json'))['velocity']
    for k,hi in [('el',.5),('resist',.35),('servo',.19),('kservo',.16),('blend',1.)]:
        v[k]=round(float(np.clip(t[k]+hi*s*rng.normal(),0,hi) if k in t else rng.uniform(0,hi)),5)
    return v
def train(tag,workers):
    d=TMP/tag;d.mkdir(exist_ok=False)
    rng=np.random.default_rng(783284)
    initial=[F.prior]+list(U.make(64))
    (d/'plan.json').write_text(json.dumps(dict(source=fingerprint(__file__),plant=fingerprint(F.__file__),
        model=MODEL,profile='A, 166 frames before and first 30 after request',hz=50,scale=1,filter=[.5,.7],
        git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())))
    allrows=[]
    with ProcessPoolExecutor(workers,initializer=F.init) as pool:
        for t in range(13):
            v=initial if not t else [propose(rng,elite[int(rng.integers(len(elite)))],.66*.13**(t/12.)) for _ in range(112)]
            results=list(pool.map(evaluate,v,chunksize=2))
            rows=list(zip(v,results))
            with gzip.open(d/f'fit{t:02}.gz','xt') as f:json.dump(rows,f)
            allrows.extend(rows);allrows.sort(key=lambda z:z[1][0])
            elite=[p for p,o in allrows[:7]]
            print(t,round(allrows[0][1][0],3),flush=True)
    top=[]
    for p,o in allrows:
        if all(sum(((p[k]-z[k])/F.radius[k])**2 for k in F.radius)>.14 for z in top):top.append(p)
        if len(top)>=64:break
    # No late/outcome evaluation before this lock. Include original anchors.
    top+=[F.prior,dict(F.prior,fir=json.load(open(HERE/'balance/velocity01/plan.json'))['velocity'])]
    (d/'lock.json').write_text(json.dumps(top))
def check(tag,workers,post):
    d=TMP/tag
    top=json.load(open(d/'lock.json'))
    jobs=[(j,i,v) for j,v in enumerate(top) for i in [0,1]]
    name='post' if post else 'pre'
    with ProcessPoolExecutor(workers,initializer=C.prepare,initargs=(post,)) as pool,gzip.open(d/(name+'.gz'),'xt') as f:
        for row in pool.map(U.one,jobs,chunksize=2):f.write(json.dumps(row)+'\n')
    (d/(name+'.json')).write_text(json.dumps(dict(n=len(jobs),sha=fingerprint(d/(name+'.gz')))))
if __name__=='__main__':
    workers=int(sys.argv[1])
    if len(sys.argv)==2:train('timing01',workers)
    check('timing01',workers,'post' in sys.argv)
