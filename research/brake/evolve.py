"""Optimize on paired development keys only. Preserve per-key outcomes."""
from .screen import *
def seeds():
    base=[]
    off=[-1]+[0]*11
    for h,k,a in [(.06,.08,.08),(-.06,.06,.035),(0,.14,.07),(-.02,.04,-.03)]:
        x=[48,.075,.06,.10,h,k,a,0,0,1,0,1]
        base.extend([x+off+[0,0],x+[0]+x[1:]+[30,.7]])
    return base
lo=np.array([15,.0,-.01,.016,-.25,-.20,-.23,-.27,0,1,-.8,.12])
hi=np.array([145,.18,.23,.28,.25,.30,.30,.29,.998,18,.55,1])
sd=np.array([22,.035,.036,.04,.054,.06,.06,.07,.27,3,.23,.26])
def mut(rng,k,s,route):
    def change(x):
        a=np.asarray(x,float)
        b=np.clip(a+sd*s*rng.normal(size=len(a))*(rng.random(len(a))<rng.uniform(.28,.99)),lo,hi)
        b[0]=round(b[0])
        return b.round(6).tolist()
    a=change(k[:12])
    if not route:return a+[-1]+[0.]*13
    b=change(k[12:24] if k[12]>=0 else k[:12])
    b[0]=0
    return a+b+[int(np.clip(round((k[24] or 28)+rng.normal()*s*10),9,66)),round(float(rng.uniform() if not k[25] else np.clip(k[25]+rng.normal()*.2,0,1)),5)]
def test(job):
    key,config=job
    H.params(config)
    return evaluate((key,list(config)))
def score(data,config):
    out=[]
    for name,k in config.items():
        a=Counter()
        for key,g in data:
            v=g[name];base=g['student']
            a['falls']+=v['fall']
            a['saved']+=base['fall'] and not v['fall']
            a['new']+=not base['fall'] and v['fall']
            a['wood']+=key[4]=='wood' and v['fall'] and not base['fall']
            a['done']+=v['done']
            a['limit']+='limit' in v['hard']
            a['refused']+=v['refused']
            a['lost']+=base['done'] and not v['done']
        # Balance the deliberate excess of past failures.
        value=round(a['falls']+.85*a['new']+a['wood']+.3*a['limit'],4)
        out.append((value,-a['done'],name,k,dict(a)))
    return sorted(out)
def search(tag,n,gens,ref='bank01',module='reflex.c'):
    rng=np.random.default_rng(172446)
    source=read(ref,OUT)
    d=plan(tag,[k for k,g in source],{},ref=ref,module=module)
    elite=seeds()
    t0=time.time()
    with ProcessPoolExecutor(n,initializer=install,initargs=({'init':elite[0]},'original',module))as pool:
        for j in range(gens):
            p=elite.copy()
            for i in range(16):
                parent=elite[int(rng.integers(len(elite)))]
                if i%5==1:parent=seeds()[int(rng.integers(8))]
                p.append(mut(rng,parent,.98*(.26**(j/gens)) if i%4 else 1.,i%2))
            cfg={str(i):v for i,v in enumerate(p)}
            idx=[]
            for yes in [True,False]:
                candidates=[i for i,(_,g) in enumerate(source) if bool(g['student']['fall'])==yes]
                idx.extend(rng.choice(candidates,size=min(len(candidates),28 if yes else 38),replace=False).tolist())
            data=[]
            with gzip.open(d/f'g{j:02}.gz','xt',compresslevel=2)as f:
                f.write(json.dumps(cfg)+'\n')
                for i,(k,g) in zip(idx,pool.map(test,((source[i][0],cfg) for i in idx),chunksize=1)):
                    assert k==source[i][0]
                    group=dict(source[i][1],**g)
                    assert len({(v['lag'],v['imu'])for v in group.values()})==1
                    assert len({v['prefix']for name,v in group.items()if name not in ('q12','onnx')})==1
                    f.write(json.dumps([k,group],separators=(',',':'))+'\n')
                    data.append((k,group))
            assert len(data)==len(idx)
            ranks=score(data,cfg)
            elite=[]
            for typ in [False,True]:
                best=[v for v in ranks if bool(v[3][12]>=0)==typ]
                elite.extend(v[3]for v in best[:3])
                print(tag,j,typ,best[0][-1],round(time.time()-t0),flush=True)
            (d/f'rank{j:02}.json').write_text(json.dumps(ranks))
    (d/'end.json').write_text(json.dumps(dict(gens=gens,seconds=time.time()-t0)))
if __name__=='__main__':search(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]))
