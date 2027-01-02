"""RR02 isolated sit-to-stand trial. Keep RR01 evidence immutable."""
import sys, json, hashlib, gzip
from concurrent.futures import ProcessPoolExecutor
from rr import run
from rr.controller import HERE, host, patch
from rr.front import build

def code():
    return build((HERE/'preload.h').read_text()+(HERE/'preload.c').read_text())

def init(src):
    global lab
    with patch.object(host,'bridge_source',lambda:src):
        lab=host.Harness(host.q09_monitor(),[0]*12)

def job(case):
    rows=[]
    for actor in ('code','candidate'):
        r,y=lab.run(case,actor)
        run.check_row(case,actor,r)
        r['prefix']=hashlib.sha256(y[:r['rise_start']+18]).hexdigest()
        rows.append(r)
    return case,rows

def verify(folder):
    design=json.loads((folder/'design.json').read_bytes())
    assert hashlib.sha256(code().encode()).hexdigest()==design['source']
    with gzip.open(folder/'pairs.jsonl.gz') as f:
        rows=list(map(json.loads,f))
    assert design['cases']==[c for c,_ in rows]
    for (case,pair),expected in zip(rows,host.schedule(design['start'],design['count'],'rise'),strict=True):
        assert tuple(case)==expected
        for actor,r in zip(('code','candidate'),pair,strict=True):
            run.check_row(case,actor,r)
    return run.audit(rows)

if __name__=='__main__':
    name,start,n=sys.argv[1:]
    host.native.verify()
    folder=HERE/'evidence'/name
    folder.mkdir(exist_ok=False)
    src=code()
    cases=list(host.schedule(int(start),int(n),'rise'))
    (folder/'design.json').write_bytes(run.dump(dict(cases=cases,start=int(start),count=int(n),source=hashlib.sha256(src.encode()).hexdigest())))
    with gzip.open(folder/'pairs.jsonl.gz','xb') as out,ProcessPoolExecutor(10,initializer=init,initargs=(src,)) as p:
        for i,r in enumerate(p.map(job,cases,chunksize=4),1):
            out.write(run.dump(r))
            if i%500==0:print(i,flush=True)
    report=verify(folder)
    (folder/'summary.json').write_text(json.dumps(report,indent=2))
    print(report)
