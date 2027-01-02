"""Offline short-window system identification. Only walk windows enter the loss."""
from .lab import r,np,ct,HERE,ROOT,SYS,json,hashlib
from .arena import TMP,ProcessPoolExecutor
import gzip,sys,time
SECOND=r.BASE/'20270101T123335Z-wood-f9f69454'
def second():
    a=SECOND/'samples.jsonl.gz'
    assert hashlib.sha256(a.read_bytes()).hexdigest()=='31b011b50edc1659dd727a40fddc38eb200816cfea94afe7fa034a52e0aa72a5'
    f=[];v={}
    for row in gzip.open(a):
        z=json.loads(row);d=z.get('data',{})
        if z['kind']=='frame':f.append(d)
        if z.get('method')=='robot.health':v[z['end_ns']]=d['battery']['volts']
        if z.get('method')=='robot.zeroStatus':assert d['build']=='mdzero69-q12' and d['ort_absent']
    clock=np.array([d['t_ns'] for d in f])
    assert np.all(np.diff(clock[7165:7625])>0) # repeated held samples excluded
    ids=[r.analyze.NAMES.index(n) for n in r.phys['runtime_joint_order']]
    def axes(key):return np.ascontiguousarray(np.array([d[key] for d in f])[:,ids])
    return dict(t=clock,u=axes('targets'),q=axes('joints'),w=axes('velocities'),
      g=np.array([d['safety']['gravity'] for d in f]),gyro=np.array([d['imu']['gyro'] for d in f]),
      volt=np.interp(clock,*np.array(sorted(v.items())).T),move=np.array([d['move']['requested']for d in f]),
      policy=np.array([d['policy'] for d in f]))
def setup():
    global benches,split
    r.native.HERE=ROOT/'sim'
    benches=[];split=[]
    for read in [r.read12,second]:
        r.gap.read=read
        x,b=r.gap.setup()
        r.chair(b.sim)
        benches.append(b)
        dt=np.diff(x['t'])/1e6
        onset=np.flatnonzero(x['policy']=='sit')[0]
        ids=np.array([t for t in range(8,onset-24,24) if (x['policy'][t-8:t+24]=='walk').all()
           and (abs(dt[t-8:t+24]-20)<5).all() and (x['g'][t-8:t+24,2]<-.94).all()])
        # Time split; reserve a gap to preclude queue overlap.
        j=len(ids)*2//3
        split.append((ids[:j],ids[j+1:]) if read!=second else (ids,ids))
    assert min(len(x) for g in split for x in g)>0,split
def evaluate(arg):
    p,stage=arg;out=[]
    for b,group in zip(benches,split):
        if stage!=1 and b is benches[1]:continue
        ids=group[stage%2]
        if stage==2:ids=ids[::max(1,len(ids)//24)]
        m=r.calc(b,ids,p)
        out.append([m[k] for k in metrics])
    return np.array(out)
metrics=['q','inc','gravity','gyro','q80','gravity80','gyro80']
weights=np.array([.16,.08,.26,.22,.08,.12,.08])
def fit(tag,n,workers):
    folder=TMP/tag;folder.mkdir(exist_ok=False)
    setup()
    print('windows',[[len(g) for g in pair] for pair in split],flush=True)
    rng=np.random.default_rng(203711)
    limits={'kp':(.83,1.1),'fr':(.78,1.26),'hf':(.71,1.25),'arm':(.77,1.25),'ha':(.73,1.2),'res':(.8,1.25),'sole':(.6,1.6)}
    baseline=[{'stock':1},json.loads((r.DIR/'fit.json').read_bytes())['best'],{}]
    params=baseline+[dict(lag=int(rng.integers(1,7)),**{k:round(rng.uniform(*v),4) for k,v in limits.items()}) for _ in range(n)]
    def calc(pool,params,stage):
        data=np.array(list(pool.map(evaluate,((p,stage) for p in params),chunksize=3)))
        score=(data/np.maximum(data[0],1e-6)@weights).mean(axis=1)
        print(stage,len(data),'best score',score.min(),flush=True)
        return [(params[i],float(score[i]),data[i].tolist()) for i in range(len(data))]
    with ProcessPoolExecutor(workers,initializer=setup) as pool:
        pre=calc(pool,params,2)
        top=sorted(pre[3:],key=lambda t:t[1])[:max(32,n//10)]
        train=calc(pool,baseline+[t[0] for t in top],0)
        chosen=sorted(train[3:],key=lambda t:t[1])[:24]
        selected=baseline+[t[0] for t in chosen]
        freeze=dict(params=selected,limits=limits,metrics=metrics,weights=weights.tolist(),
           windows=[[len(g) for g in pair] for pair in split],train=train[:3]+chosen)
        (folder/'locked.json').write_text(json.dumps(freeze,indent=1))
        checks=calc(pool,selected,1)
        (folder/'check.json').write_text(json.dumps(checks))
        with gzip.open(folder/'search.gz','xt') as f:json.dump([pre,train],f)
if __name__=='__main__':fit(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]))
