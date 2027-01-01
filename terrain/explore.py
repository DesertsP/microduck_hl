"""Single-term tests and deterministic local refinements on development machines."""
import json
from pathlib import Path
from .run import batch, np
def reads(name):
    return [json.loads(line) for line in Path("runs/terrain",name,"stats.jsonl").read_text().splitlines()]

def one(seedrow):
    return tuple(seedrow[k] for k in ("seed","task","kind","stress"))

def triggered():
    for r in reads("dev01"):
        y=np.load(Path("runs/terrain/dev01/traces")/("{seed}-{task}-{kind}-{stress}-code.npz".format(**r)))["y"]
        o=y[:,16:50]
        rate=o[:,2]*o[:,4]-o[:,1]*o[:,5]
        a=abs(o[:,3]+np.clip(.07*rate,-.16,.16)).max()
        if a>.13 or r["fall"]:
            yield one(r)

def knobs(**pairs):
    keys='threshold ahead release lead gyro hip knee ankle stride roll lift ema'.split()
    assert set(pairs)<=set(keys)
    return [pairs.get(k,x) for k,x in zip(keys,[.15,.07,.06]+[0]*9)]

def screen():
    v=dict(code=None)
    for key,steps in dict(lead=[-.025,.02,.04],gyro=[-.55,.45],hip=[-.45,.45],
                          knee=[-.45,.45],ankle=[-.45,.45],stride=[.25],roll=[-.5,.5],
                          lift=[.06,-.06],ema=[.25,.5,-.16]).items():
        for f in steps:v[key+str(f)]=knobs(**{key:f})
    return v

if __name__=="__main__":
    batch("terms01",triggered(),screen(),9)

