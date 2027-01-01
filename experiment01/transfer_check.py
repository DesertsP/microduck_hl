"""Preregistered external validity check. Simulation only, after freeze.
The 205-frame wait is a duration match, not replay of physical measurements."""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
import hashlib,json,sys,time
from collections import Counter,defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
from . import frozen,drives,score
from .drive_engine import Bench
from .simulator import deadline,inputs


def grid():
    cases={"nominal":{}, "substep":{}}
    for a,label,sign in [(0,"left",1),(9,"right",-1)]:
        indices=list(range(a,a+5))
        moderate=dict(payload=dict(head=14*sign,left=4*sign,bodyx=2*sign,legsy=sign),
            zero=[[4,13],[.55*sign,-.55*sign]],torque=[indices,.94],gain=[indices,.96])
        cases[label]=moderate
        cases[label+"_hot"]=dict(**moderate,power="lowFloor",heat=[indices,10],hot=True,
            jitter=True,friction=[indices,1.1])
        cases[label+"_boundary"]=dict(payload=dict(head=22*sign,left=8*sign,
            bodyx=4*sign,legsy=sign*2),zero=[[4,13],[sign,-sign]],
            torque=[indices,.90],speed=[indices,.9],heat=[indices,20],hot=True,
            power="lowSagFloor",jitter=True,drop=a+4)
    return cases


def init(key):
    global s,control,p
    s=Bench()
    control,p=frozen.load(key)


def trial(task):
    i,name=task
    x,_=inputs(i,505,0.)
    x[205:405,0]=.12
    rows=[]
    for label in ("code","export","execution"):
        drives.configure(s,i,grid()[name],len(x))
        if name=="substep":
            s.m.opt.timestep=.0025
            s.c.ticks=8
            s.c.lag*=2
        h=hashlib.sha256(bytes(s.c)+x.tobytes())
        for v in [s.m.body_mass,s.m.body_ipos,s.m.body_inertia,s.d.qpos,s.m.jnt_range,*s.attached[:3]]:
            h.update(v.tobytes())
        if label=="execution":
            s.c.head,s.c.legs=.5,.7
        y=s.run(control,x,p) if label=="code" else s.run("onnx",x)
        z=y[:205]
        tilt=score.angles(z)[0]
        mask=int(np.bitwise_or.reduce(z[:,15].astype(int)))
        peak=float(tilt.max())
        last=float(tilt[-50:].max())
        shift=float(score.dist(z[:,:2]).max())
        slip=score.sliding(z)
        steady=bool(len(z)==205 and not mask and peak<=12 and last<=4 and shift<=.05
                    and slip<=.05 and (z[-25:,7:9]>=.2).all())
        r=score.assess(y[155:] if len(y)>155 else y,"short")
        hard=set(r["hard"])
        for bit,flag in ((1,"limit"),(2,"fall"),(4,"support"),(8,"solver"),(16,"invalid")):
            if mask&bit:
                hard.add(flag)
        if score.sliding(y)>.05:
            hard.add("slide")
        if not steady:
            r["errors"].append("entry")
        r.update(task="entry",seed=i,family=i%4,policy=label,world=name,pair=h.hexdigest(),
            success=not (hard or r["errors"]),hard=sorted(hard),entry=steady,
            entry_mask=mask,entry_peak=peak,entry_shift=shift,entry_slip=slip,entry_end=last,
            total=len(y),peak_jump=float(abs(np.diff(y[:,64:78],axis=0)).max(initial=0)))
        rows.append(r)
    assert len({r["pair"] for r in rows})==1
    return rows


def run(out,key,jobs):
    lock=json.loads(Path("experiment01/FROZEN.json").read_bytes())
    assert key==lock["id"] and Path("experiment01/DISCLOSED.json").is_file()
    base=Path("runs")/out
    base.mkdir(exist_ok=False)
    work=[(i,w) for i in range(701000,701256) for w in grid()]
    (base/"design.json").write_text(json.dumps(dict(key=key,cases=grid(),work=work)))
    d=defaultdict(Counter)
    start=time.monotonic()
    with ProcessPoolExecutor(jobs,initializer=init,initargs=(key,)) as pool,(base/"stats.jsonl").open("x") as f:
        for j,rows in enumerate(pool.map(trial,work)):
            for r in rows:
                c=d[r["world"]+"/"+r["policy"]]
                c.update(dict(n=1,passed=int(r["success"]),steady=int(r["entry"]),hard=int(bool(r["hard"]))))
                c.update(r["hard"]+r["errors"])
                f.write(json.dumps(r,allow_nan=False)+"\n")
            if j%128==0:
                deadline()
                f.flush()
                print(j,len(work),round(time.monotonic()-start),flush=True)
    (base/"summary.json").write_text(json.dumps(d,indent=1))


if __name__=="__main__":
    run(*sys.argv[1:3],int(sys.argv[3]))
