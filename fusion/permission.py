"""Permission timing sensitivity. Fixed policy, new machines, no candidate selection."""
from .blind import *
def test(item):
    job,k=item
    res=[]
    for tag,frames in [('early',25),('live',70),('late',105)]:
        group=[]
        sample=job[:2]+(tag,)
        for params in [SOFT,k]:
            r=long(sample,params)
            grant=job[0][3]+frames
            r['grant']=grant
            assert r['attempt']<0 or r['attempt']>=grant
            group.append({n:r[n] for n in ('fall','attempt','grant','stable','served','relapse','north','continued','head_ns','peaks','hash')})
        res.append(group)
    return job,res
def run():
    k=verify()
    jobs=[(t,k)for start in [113200000,113201000]for t in j.schedule(start)if t[-1]=='live']
    sys.path.insert(0,str(root.parent))
    with ProcessPoolExecutor(12,initializer=start_score) as pool,gzip.open(archive/'permission.gz','xt')as f:
        for i,v in enumerate(pool.map(test,jobs,chunksize=3)):
            f.write(json.dumps(v,default=float)+'\n')
            if i%300==0:print(i,dt.datetime.now(),flush=True)
if __name__=='__main__':run()
