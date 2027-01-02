from .search import *
def rank(path):
    history=list(map(json.loads,path.open()))
    scores={}
    for row in history:
        ref=np.array(row['cost'][0])
        for i,k in enumerate(row['ks'][1:],1):
            d=np.array(row['cost'][i])-ref
            scores.setdefault(tuple(k),[]).append(d)
    def judge(key):
        d=np.array(scores[key])
        return float((d.sum()+d[:,0].sum()*1.5)/len(d)+8/np.sqrt(len(d)))
    return [list(k)for k in sorted(scores,key=judge) if len(scores[k])>=4]
def arms():
    picks=rank(out/'joint01.jsonl')
    a=[[-1]+initial[1:],initial]
    for n in [3,4]:
        for i in (0,1):
            k=(picks[0] if i else initial).copy()
            k[27]=n
            a.append(k)
    return a+picks[:4]
def compare(name,seed,size,ks,workers=4):
    sys.path.insert(0,str(root.parent))
    jobs=panel(seed,size)
    start=time.time()
    log=out/(name+'.jsonl')
    assert not log.exists()
    emit(log,dict(ks=ks,seed=seed,size=size))
    with ProcessPoolExecutor(workers,initializer=init) as pool:
        for i,row in enumerate(pool.map(probe,[(job,ks)for job in jobs])):
            emit(log,dict(job=jobs[i],row=row))
            if i%50==0:print(i,round(time.time()-start,1),flush=True)
    report(log)
def report(log):
    h,*data=map(json.loads,log.open())
    for i,rr in enumerate(zip(*(r['row'] for r in data))):
        a=summary(rr)
        a['success']=sum(v['served']>=0 and v['relapse']<0 for v in rr if 'stable' in v)
        a['failseat']=sum(bool(v['hard']) for v in rr if 'done' in v)
        print(i,a)
if __name__=='__main__':compare('compare1',111610000,24,arms())
