"""Once selected, replay an archived candidate and query velstand for its
off-policy public observations. Kinematics and measurements are not reset.
The policy used to generate each trajectory stays unmodified throughout."""
import json,gzip,time,hashlib,argparse,sys
from pathlib import Path
import numpy as np
from . import screen
from .prepare import OUT,obs
from .probe import key,data
from .diagnose import replay
from .collect import query,verify

def digest(b):return hashlib.sha256(b).hexdigest()
def harvest(name,model,actors):
    dest=OUT/name
    dest.mkdir(exist_ok=False)
    metadata=dict(start=time.time(),actors=actors,source=digest(Path(__file__).read_bytes()),
                  model=verify()[2]['model/policy.onnx'],selections={})
    X=[]
    for pair in actors:
        label,actor=pair.split('/',1)
        folder=OUT/label
        config=json.loads((folder/'design.json').read_bytes())
        code=gzip.decompress((folder/'program.c.gz').read_bytes())
        assert digest(code)==config['source']
        screen.init(code.decode(),config['variants'])
        rows=sorted([r for r in data(folder) if r['actor']==actor and r['first_trigger']>=0],key=key)
        assert rows
        metadata['selections'][pair]=dict(count=len(rows),stats=digest((folder/'stats.jsonl').read_bytes()),
                                           code=config['source'])
        for row in rows:
            y,aux=replay(row)
            o=obs(row,y); f=np.arange(len(o))-row['first_trigger']
            use=(f>=-4)&((f<=60)|((f%3==0)&(aux[:,3]>0)))&(o[:,5]<-.95)
            X.append(o[use])
        print(pair,len(rows),sum(map(len,X)),time.time()-metadata['start'],flush=True)
    x=np.vstack(X)
    y=query(model,x)
    np.savez(dest/'targets.npz',x=x,y=y)
    metadata.update(n=len(x),elapsed=time.time()-metadata['start'],xdigest=digest(x),ydigest=digest(y))
    (dest/'complete.json').write_text(json.dumps(metadata,indent=2))

if __name__=='__main__':harvest(sys.argv[1],sys.argv[2],sys.argv[3:])
