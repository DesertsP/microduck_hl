from .selection import *
def propose(old,rng):
    k=evolve(old[:48],rng)
    z=np.array(old[48:],'d')
    if z[0]==0 or rng.random()<.1:
        z=np.array([124,.35,.22,.18,.06,1.5,.13,0.])
    z+=rng.normal(size=8)*[18,.18,.14,.09,.05,.32,.02,.1]
    z=np.clip(z,[76,-.18,-.25,-.15,-.2,.5,.075,-.4],[240,.9,.72,.5,.27,3.,.24,.4])
    k=k+np.round(z,6).tolist()
    if rng.random()<.48:
        for ix in (1,2,3,4,5,6,7,9,27):k[ix]=old[ix]
    if rng.random()<.22:k[27]=4
    return k
def compute(item):
    job,k=item
    if isinstance(job[0],tuple):
        r=long(job,k)
        base=loss(dict(r,rms=0.,delta=r['changes']),job)
        base[0]*=2.
        base[1]+=24*(r['relapse']>=0)+30*(r['fall']>=0 and r['stable']<0)+1000*r['replay']
        base[4]+=10*(not r['north'])+7*(r['continued']==False)
        return base
    return loss(chair(job,k),job)
def final_search():
    sys.path.insert(0,str(root.parent))
    elite=[anchor(),extend(json.loads((out/'screen/decision.json').read_text())['k'])]
    elite.append(anchor());elite[-1][9]=26
    rng=np.random.default_rng(9018)
    log=out/'joint03.jsonl'
    assert not log.exists()
    end=dt.datetime.fromisoformat('2027-01-02T13:01:00+08:00').timestamp()
    with ProcessPoolExecutor(12,initializer=start_score) as pool:
        for g in range(145):
            if time.time()>end:break
            seed=111420000+g*600
            jobs=mix(seed)
            jobs[20]=jobs[20][:2]+('halt',)
            jobs[21]=jobs[21][:2]+('cancel',)
            ks=[anchor()]+elite+[propose(elite[i%3],rng)for i in range(6)]
            values=list(pool.map(compute,[(job,k)for job in jobs for k in ks],chunksize=2))
            cost=np.array(values).reshape(len(jobs),len(ks),7).sum(0)
            d=cost-cost[0]
            score=d.sum(1)+np.maximum(d,0).max(1)*.55
            keep=[]
            for i in score.argsort():
                if ks[i] not in keep:keep.append(ks[i])
                if len(keep)==3:break
            elite=keep
            emit(log,dict(g=g,seed=seed,ks=ks,cost=cost.tolist(),win=int(score.argmin())))
            print(g,round(float(min(score)),3),flush=True)
def review():
    folder=out/'review'
    folder.mkdir()
    sys.path.insert(0,str(root.parent))
    prior=json.loads((out/'screen/decision.json').read_text())['k']
    ks=[SOFT,prior,anchor()]
    for i in [12,25]:
        k=anchor()
        k[9]=i;k[48:]=[126,.35,.20,.15,.04,1.35,.12,0.]
        ks.append(k)
    ks.extend(rank(out/'joint03.jsonl')[:5])
    (folder/'arms.json').write_text(json.dumps(dict(ks=ks)))
    with ProcessPoolExecutor(12,initializer=start_score)as pool:
        for name,rows in panels(112200000).items():
            dump_rows(folder,name,pool,rows,ks)
    a=aggregate(folder)
    (folder/'decision.json').write_text(json.dumps(a,indent=2))
    print('final',a['winner'],a['values'][a['winner']],flush=True)
if __name__=='__main__':
    if sys.argv[1]=='run':final_search()
    review()
