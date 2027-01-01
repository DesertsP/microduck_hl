"""Both policies run through the same R01 host, G37 gains and RR01 command panel."""
from .suite import *
from collections import Counter
from v2.regress import harness
def init_host(src):
    global host,policies
    host=harness.Harness(src,LOCK['sources']['merged'][1])
    policies=[host.dll.adaptive,host.dll.candidate]
def run_host(c):
    out=[]
    for fn in policies:
        host.dll.adaptive=fn
        host.back.policies['candidate']=fn
        r,y=host.run(c,'candidate')
        out.append({k:r[k] for k in ['success','fall','trajectory','kind','hard','audit_hard','errors','jump','walk_jump'] if k in r})
    return c,out
def regression(name,src,start,n,workers=7):
    folder=OUT/name;folder.mkdir(exist_ok=False)
    cases=list(harness.schedule(start,n))
    (folder/'design.json').write_text(dump(dict(start=start,count=n,cases=cases,src=sha(src.encode()))))
    begin=time.time()
    total={}
    with ProcessPoolExecutor(workers,initializer=init_host,initargs=(src,)) as pool,gzip.open(folder/'pairs.jsonl.gz','xb') as f:
        for i,(c,ab) in enumerate(pool.map(run_host,cases,chunksize=3)):
            b,z=ab
            f.write((dump([c,ab])+'\n').encode())
            total.setdefault(c[0],Counter()).update(dict(n=1,same=b['trajectory']==z['trajectory'],base=b['success'],
             passed=z['success'],lost=b['success'] and not z['success'],added=not b['fall'] and z['fall'],
             basefall=b['fall'],testfall=z['fall'],hard=bool(set(z['hard']+z['audit_hard'])-set(b['hard']+b['audit_hard']))))
    end=dict(elapsed=time.time()-begin,episodes=len(cases)*2,summary=total,sha256=sha((folder/'pairs.jsonl.gz').read_bytes()))
    (folder/'end.json').write_text(dump(end));print(total,flush=True)
if __name__=='__main__':
    from .integrate import draft
    regression('regression',draft(),8230000,16,4)

