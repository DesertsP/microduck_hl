"""Diagnostic only: change from sustained light reverse to forward."""
from rr import run
from rr.controller import HERE, walk, host, patch
from reverse import run as reverse
from concurrent.futures import ProcessPoolExecutor
import gzip,json

def init():
    global lab
    lab=host.Harness(walk(*json.loads((HERE/'config.json').read_bytes())['walk']),[0]*12)

def command(seed,task):
    speed,duration=map(int,task.split('_'))
    x,_=reverse.inputs(seed,duration+275,0.,noise=True)
    j=50+duration
    spans=[(50,j,(-speed*.001,0.,0.)),(j,j+125,(.16,0.,0.))]
    for a,b,v in spans:
        x[a:b,:3]=v
    return x,spans,50,j

def pair(c):
    with patch.object(reverse,'command',command):
        return c,[lab.run(c,actor)[0] for actor in ('code','candidate')]

if __name__=='__main__':
    folder=HERE/'evidence'/'switch'
    folder.mkdir(exist_ok=False)
    cases=[('reverse',i,f'{v}_{d}',g,'base') for i in range(9711000,9711032)
           for v in (21,30,34) for d in (145,175,230) for g in ('wood','mat')]
    with ProcessPoolExecutor(6,initializer=init) as p,gzip.open(folder/'pairs.jsonl.gz','xb') as out:
        rows=list(p.map(pair,cases,chunksize=6))
        for r in rows:out.write(run.dump(r))
    result=run.audit(rows)
    print(result)
    (folder/'summary.json').write_text(json.dumps(result,indent=2))
