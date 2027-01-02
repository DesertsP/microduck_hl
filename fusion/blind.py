"""Independent trial execution after a single sealed selection. Shards are append-only."""
from .freeze import *
def branch(item):
    job,k=item
    return job,fork.run((job,[SOFT,k]))
def sealed_plan():
    jobs=panels(113000000,True)
    jobs['fork']=[t for t in j.schedule(113050000) if t[-1]=='live' and t[0][-1]==1.2]
    return jobs
def run():
    sys.path.insert(0,str(root.parent))
    k=verify()
    archive.mkdir(exist_ok=False)
    p=sealed_plan()
    (archive/'manifest.json').write_text(json.dumps(dict(
        lock=digest(locked/'lock.json'),cases={t:[len(x),j.sha(json.dumps(x).encode())]for t,x in p.items()},
        actors=['soft','fusion','main','execution'],seat=['soft_transfer','fusion','earlier','runner2Settle','sitstand'],
        fork=['soft','fusion','execution'],time=dt.datetime.now().astimezone().isoformat()),indent=2))
    with ProcessPoolExecutor(12,initializer=start_score) as pool:
        for n in ['long','seat','short']:
            batch={'long':2190,'seat':1152,'short':4320}[n]
            for i in range(0,len(p[n]),batch):
                dump_rows(archive,n+str(i//batch),pool,p[n][i:i+batch],[SOFT,k],True)
    with ProcessPoolExecutor(12,initializer=fork.boot) as pool,gzip.open(archive/'fork.gz','xt',compresslevel=2) as f:
        for result in pool.map(branch,[(job,k)for job in p['fork']],chunksize=2):
            f.write(json.dumps(result,default=float,separators=(',',':'),allow_nan=False)+'\n')
    (archive/'hashes.json').write_text(json.dumps({z.name:digest(z)for z in archive.iterdir()},indent=2))
    print('complete',dt.datetime.now(),flush=True)
if __name__=='__main__':run()
