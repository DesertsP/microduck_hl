from rr.front import *
if __name__=='__main__':
    from rr.learn import read,fit
    a,ca=read('new');b,cb=read('more')
    x=np.concatenate([a,b]);items=ca+cb
    r,_=fit(x,items,18,8);r2,_=fit(x,items,26,4)
    cases=[(c,18 if r[i]>1.08 else 26) for i,(c,z) in enumerate(items) if (r[i]>1.08 or r2[i]>1.08) and z['fall'] and (z['rejected'] or 200)>26]
    print(cases,flush=True)
    rng=np.random.default_rng(811)
    grid=[]
    for j in [18,26]:
        for n in (6,12,18):
            for v in rng.uniform([-.1,-.32,-.32],[.36,.14,.1],(24,3)):
                grid.extend(([*v,n,j],c) for c,start in cases if j==start)
    with ProcessPoolExecutor(10,initializer=init) as p,open('runs/active.jsonl','x') as out:
        for item,res in zip(grid,p.map(job,grid,chunksize=4),strict=True):
            print(json.dumps([*item,*res]),file=out)
