"""Efficient q09 DEVELOPMENT reference collection on new 963xxxx cases.
Save observations directly from each original score run. Check the complete
96-channel SHA-256 at generation time. Keep original diagnostic trajectories
for hard events only. Full cohort pairing is performed by crosscheck.py.
"""
from .expand import init
from . import expand
from .prepare import obs
from .screen import OUT,mp,key,digest,json,np,time,Path,argparse,subprocess
from .probe import name
from itertools import product
def job(k):
    r,y,_=expand.b.run(*k,trace=True)
    assert digest(y)==r['trajectory']
    o=obs(r,y)
    f=np.ascontiguousarray(y[:,[7,8,9,10,11,12,13,14,0]],dtype=np.float32)
    if r['hard']:np.savez_compressed(expand.d/(name(r)+'-code.npz'),y=y)
    return r,o,f

def main():
    p=argparse.ArgumentParser()
    p.add_argument('label')
    p.add_argument('start',type=int)
    p.add_argument('n',type=int)
    p.add_argument('--workers',type=int,default=3)
    a=p.parse_args()
    assert 9630000<=a.start<a.start+a.n<=9640000 and 1<=a.workers<=4
    path=OUT/a.label
    cache=OUT/(a.label+'_cache')
    cfg=vars(a).copy()
    cfg.update(kinds=['wood','mat','enter','exit','split','splitR','patch'],
               tasks=['short14','short20','short30','turnL','turnR'],stress=['base'])
    cases=list(product(range(a.start,a.start+a.n),cfg['tasks'],cfg['kinds'],cfg['stress']))
    path.mkdir(exist_ok=False);(path/'traces').mkdir();cache.mkdir(exist_ok=False)
    now=time.time()
    design=dict(opts=cfg,source=digest(Path(__file__).read_bytes()),start=now,direct=True,
                head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
    (path/'design.json').write_text(json.dumps(design,indent=1))
    arrays=[np.lib.format.open_memmap(cache/(n+'.npy'),mode='w+',dtype='f4',shape=(len(cases),410,w))
            for n,w in [('obs',51),('force',9)]]
    n=fall=passed=hard=0
    with (path/'stats.jsonl').open('x') as f, mp.get_context('spawn').Pool(a.workers,init,(path,)) as pool:
        for r,o,s in pool.imap(job,cases,chunksize=4):
            assert key(r)==cases[n]
            for src,dst in zip([o,s],arrays):
                dst[n,:len(src)]=src
                dst[n,len(src):]=0.
            f.write(json.dumps(r,separators=(',',':'),allow_nan=False)+'\n')
            n+=1;fall+=r['fall'];passed+=r['success'];hard+=bool(r['hard'])
    for arr in arrays:arr.flush()
    h=digest((path/'stats.jsonl').read_bytes())
    manifest=dict(source=path.as_posix(),sha256=h,observations=digest(arrays[0]),n=n)
    result=dict(seconds=time.time()-now,n=n,fall=fall,passed=passed,sha256=h,retained_hard=hard)
    (path/'complete.json').write_text(json.dumps(result,indent=1))
    (cache/'manifest.json').write_text(json.dumps(manifest))
    print(result,flush=True)
if __name__=='__main__':main()
