"""Stratified paired search over capture/settling parameters.
Baseline rows from the exact same keys are reused after raw trace checks.
"""
from .challenge import *
from . import arena as A
def init(src):
    A.init(src,None,False)
    raw=A.raw
    def wrap(act,x,p):
        if push:
            i,amount=push
            x[i:i+5,7]=amount/.1
        return raw(act,x,p)
    A.raw=wrap
def evaluate(job):
    global push
    key,arms=job
    push=(150+key[1]+key[7],key[8]) if len(key)>7 else None
    results=[]
    for k in arms:
        A.bank['v']=np.asarray(k,float),np.zeros(1)
        v=A.run(key[:7],'v')
        results.append([int(v['fall']),int(v['done']),int(v['refused']),int('limit' in v['hard']),v['hash'][:16]])
    return results
LOW=[.044,.05,.008,20,.015,-.035,.20,24.,4.,.65,-.12,-.28,.25,0.,.18]
HIGH=[.175,.21,.11,44,.129,.05,1.,165.,35.,1.26,.68,.45,1.25,1.45,.39]
STD=np.array([.026,.030,.022,6,.025,.018,.1,22,6,.073,.12,.12,.16,.40,.055])
def proposal(rng,elite,n,scale):
    bag=[np.array(k) for k in elite]
    while len(bag)<n:
        x=elite[int(rng.integers(len(elite)))]
        if rng.random()<.28:x=.5*(x+elite[int(rng.integers(len(elite)))])
        amp=scale*rng.uniform(.4,1.3)
        y=x+amp*STD*rng.normal(size=len(x))*(rng.random(len(x))<rng.uniform(.2,1.))
        y=np.clip(y,LOW,HIGH)
        if rng.random()<.6:y[-1]=.39
        if not any(np.array_equal(y,a) for a in bag):bag.append(y)
    return bag
def select(tag,folder,workers,generations,pop):
    rng=np.random.default_rng(5327217)
    src=P.combined()
    refs=[tag+'original',tag+'push']
    data=[read(t) for t in refs]
    plans=[json.loads((TMP/t/'plan.json').read_bytes()) for t in refs]
    assert all(p['ext']==sha(src) and p['model']==MODEL and p['controller']==sha(source()) for p in plans)
    arms=['step','front_step','rear_step','both_step']
    def loss(a):
        return [sum(g[a]['fall'] for k,g in rows) for rows in data]
    choices={a:loss(a) for a in arms}
    label=min(arms,key=lambda a:choices[a][0]*2+choices[a][1])
    origin=plans[0]['params'][label][0]
    d=TMP/folder;d.mkdir(exist_ok=False)
    cfg=dict(refs=refs,label=label,arms=choices,params=origin,git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
         source=sha(src),refs_sha=[fingerprint(TMP/t/'stats.gz') for t in refs],count=generations,size=pop,model=MODEL)
    (d/'plan.json').write_text(json.dumps(cfg))
    elite=[np.array(origin[40:])]
    start=time.time()
    # The pre-sit fall cannot be influenced by an action-only controller.
    eligible=lambda k,v: not v['fall'] or (v['tick'] or 0)>0
    risky=[[i for i,(k,g) in enumerate(rows) if g[label]['fall'] and eligible(k,g[label])] for rows in data]
    rescued=[[i for i,(k,g) in enumerate(rows) if not g[label]['fall'] and g['joint']['fall']] for rows in data]
    clean=[[i for i,(k,g) in enumerate(rows) if not g[label]['fall'] and not g['joint']['fall']] for rows in data]
    penalties=[Counter(),Counter()]
    with ProcessPoolExecutor(workers,initializer=init,initargs=(src,)) as pool:
        for gen in range(generations):
            candidates=proposal(rng,elite,pop,max(.24,1.-gen/generations))
            vector=[origin]+[origin[:40]+z.tolist() for z in candidates]
            ids=[]
            for j in range(2):
                a=set(i for i,count in penalties[j].most_common(9))
                for group,count in zip([risky,rescued,clean],[[22,14,16],[46,25,8]][j]):
                    a.update(map(int,rng.choice(group[j],min(count,len(group[j])),False)))
                ids.extend((j,i) for i in sorted(a))
            raw=list(pool.map(evaluate,[(data[j][i][0],vector) for j,i in ids]))
            for (j,i),r in zip(ids,raw):assert r[0][4]==data[j][i][1][label]['hash'][:16]
            f,ok,bad,lim=np.array([[v[:4] for v in line]for line in raw]).transpose(2,1,0)
            impact=np.array([j for j,i in ids],bool)
            # Score both strata with explicit extra cost for a new loss.
            weight=np.where(impact,1,2)
            new=f*(1-f[0]);diff=f[0]-f
            rank=sorted(range(1,len(vector)),key=lambda k:(
                int((new[k]*2-diff[k])@weight),int(f[k].sum()),int(-ok[k].sum()),int(bad[k].sum())))
            elite=[candidates[k-1] for k in rank[:4]]
            for j,i in [ids[ix] for ix in np.flatnonzero(new[rank[:4]].any(axis=0))]:
                penalties[j][i]+=1
            top=rank[0]
            scores=[[int(k),int(diff[k,~impact].sum()),int(diff[k,impact].sum()),int(new[k].sum()),int(ok[k].sum())] for k in rank]
            with gzip.open(d/f'{gen:02}.gz','xt') as out:json.dump(dict(keys=ids,vectors=vector,rows=raw,rank=scores),out)
            print(folder,gen,len(ids),scores[0],round(time.time()-start),flush=True)
    (d/'final.json').write_text(json.dumps([origin[:40]+t.tolist() for t in elite]))
if __name__=='__main__':select(sys.argv[1],sys.argv[2],*map(int,sys.argv[3:]))
