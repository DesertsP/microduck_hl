"""Joint posture / reactive braking search. Fixed q13 reference, separate bags."""
from .evolve import *
from . import posture
import itertools
extra=[0.,0.,0.,1.,0.,0.,.025,.15,0.,0.,0.,0.,.025]
def warm():
    a=posture.first()
    frozen=[a[n] for n in ['p12','p10','p5','p6']]
    warm=[x+extra for x in seeds()[:4]]
    for i in [5,7]:
        r=json.load(open(OUT/'reflex01'/f'rank{i:02}.json'))
        for b in [False,True]:
            x=next(v[3] for v in r if (v[3][12]>=0)==b)
            warm+=[x+extra,x+[0.]*13]
    return frozen+warm
def vary(rng,v,s,route):
    a=mut(rng,v[:26],s*.65,route)
    lo=np.array([0,0,0,0,-.09,-.10,-.09,-.06,-.2,0,-.12,-.10,-.12])
    hi=np.array([.6,.6,.9,1,.09,.10,.11,.34,.2,1,.12,.13,.14])
    sd=np.array([.16,.14,.18,.28,.022,.023,.025,.068,.06,.3,.04,.037,.045])
    z=np.clip(np.array(v[26:])+sd*rng.normal(size=13)*s*(rng.random(13)<rng.uniform(.25,.82)),lo,hi)
    z[rng.random(13)<.05]=0.
    if route and rng.random()<.22:
        a[12:24]=[0]+a[1:12];a[25]=1.
    if rng.random()<.07:a[4:8]=[0.]*4
    return a+z.round(6).tolist()
def bank():
    data=read('bank01',OUT)+read('bank02',OUT)
    assert len({tuple(k) for k,g in data})==len(data)
    return data
def sample(rng,data):
    bags=[[],[],[],[]]
    for j,(k,g) in enumerate(data):
        idx=3 if len(k)==7 else 2 if k[-1]<0 else 0 if g['student']['fall'] else 1
        bags[idx].append(j)
    return list(itertools.chain.from_iterable(rng.choice(bag,size=n,replace=False).tolist()for bag,n in zip(bags,[28,36,34,20])))
def ranking(data,config):
    out=[]
    for name,k in config.items():
        a=Counter();loss=0.
        for key,g in data:
            v=g[name];base=g['student']
            group='plain' if len(key)==7 else 'rear' if key[-1]<0 else 'front'
            fresh=v['fall'] and not base['fall']
            a['falls']+=v['fall'];a[group]+=v['fall']
            a['saved']+=base['fall'] and not v['fall']
            a['new']+=fresh;a[group+'new']+=fresh
            a['wood']+=key[4]=='wood' and fresh
            a['done']+=v['done']
            a['limit']+='limit' in v['hard']
            a['refused']+=v['refused']
            a['lost']+=base['done'] and not v['done']
            penalty=1 if group=='front' else 1.5 if group=='rear' else 2.
            loss+=penalty*(v['fall']-int(base['fall'])+1.25*fresh)+(key[4]=='wood')*fresh
        out.append((round(loss+.5*a['limit'],4),-a['done'],name,k,dict(a)))
    return sorted(out)
def optimize(tag,n,gens):
    data=bank();rng=np.random.default_rng(813713)
    d=plan(tag,[k for k,g in data],{},ref=['bank01','bank02'],module='reflex2.c')
    seed=warm();elite=list(seed)
    t0=time.time()
    with ProcessPoolExecutor(n,initializer=install,initargs=({'init':seed[0]},'original','reflex2.c'))as pool:
        for j in range(gens):
            p=elite.copy()
            for i in range(16 if j else 6):
                source=seed if i%6==0 else elite
                k=source[int(rng.integers(len(source)))]
                if j and i%4==1:
                    other=elite[int(rng.integers(len(elite)))]
                    k=k[:12]+other[12:26]+k[26:]
                p.append(vary(rng,k,1.0 if i%5==1 else .93*.28**(j/gens),i%2))
            config={str(i):v for i,v in enumerate(p)}
            ids=sample(rng,data)
            scored=[]
            with gzip.open(d/f'g{j:02}.gz','xt',compresslevel=2)as f:
                f.write(json.dumps(config)+'\n')
                for i,(k,g) in zip(ids,pool.map(test,((data[i][0],config)for i in ids),chunksize=1)):
                    assert k==data[i][0]
                    group=dict(data[i][1],**g)
                    assert len({(v['lag'],v['imu'])for v in group.values()})==1
                    assert len({v['prefix']for name,v in group.items()if name not in ('q12','onnx')})==1
                    f.write(json.dumps([k,group],separators=(',',':'))+'\n')
                    scored.append((k,group))
            assert len(scored)==len(ids)
            ranks=ranking(scored,config)
            elite=[]
            for typ in [False,True]:
                best=[v for v in ranks if bool(v[3][12]>=0)==typ]
                elite.extend(v[3]for v in best[:3])
                print(tag,j,typ,best[0][-1],round(time.time()-t0),flush=True)
            (d/f'rank{j:02}.json').write_text(json.dumps(ranks))
    (d/'end.json').write_text(json.dumps(dict(gens=gens,seconds=time.time()-t0)))
if __name__=='__main__':optimize(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]))
