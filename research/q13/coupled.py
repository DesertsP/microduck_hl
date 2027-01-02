"""Constrain both recordings to one common cause model. No later states or labels."""
from .arena import *
from . import timing as T
def evaluate(a):
    x,y=T.evaluate(a),T.evaluate(a,1)
    s=max(x[0],y[0])+.5*min(x[0],y[0])
    return s,x,y
def bounded(p):
    p=dict(p)
    p['fir']=json.load(open(HERE/'balance/velocity01/plan.json'))['velocity']
    p['blend']=1.
    for k in ['mount','hip','knee','ankle','side','root','toe','arm','res']:
        b=T.F.prior[k];r=T.F.radius[k]*.65
        p[k]=float(np.clip(p[k],b-r,b+r))
    return p
def train(workers):
    d=TMP/'coupled02';d.mkdir(exist_ok=False)
    rng=np.random.default_rng(813562)
    initial=[T.F.prior]+list(T.U.make(72))
    (d/'plan.json').write_text(json.dumps(dict(source=fingerprint(__file__),timing=fingerprint(T.__file__),
       model=MODEL,profile='A+B through frame 29 each',hz=50,scale=1,filter=[.5,.7],
       git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())))
    allrows=[]
    with ProcessPoolExecutor(workers,initializer=T.F.init) as pool:
        for i in range(12):
            proposals=initial if not i else [T.propose(rng,elite[int(rng.integers(len(elite)))],.65*.12**(i/11.)) for _ in range(96)]
            v=list(map(bounded,proposals))
            rows=list(zip(v,pool.map(evaluate,v,chunksize=2)))
            with gzip.open(d/f'fit{i:02}.gz','xt') as f:json.dump(rows,f)
            allrows.extend(rows);allrows.sort(key=lambda z:z[1][0])
            elite=[p for p,o in allrows[:10]]
            print(i,round(allrows[0][1][0],3),flush=True)
    top=[]
    for p,o in allrows:
        if all(sum(((p[k]-z[k])/T.F.radius[k])**2 for k in T.F.radius)>.14 for z in top):top.append(p)
        if len(top)>=64:break
    (d/'lock.json').write_text(json.dumps(top+[bounded(T.F.prior)]))
if __name__=='__main__':
    workers=int(sys.argv[1])
    if len(sys.argv)==2:train(workers)
    T.check('coupled02',workers,'post' in sys.argv)
