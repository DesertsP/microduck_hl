"""Unscored numerical sensitivity. No selection or official seeds."""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
from concurrent.futures import ProcessPoolExecutor
from collections import Counter,defaultdict
import json
from pathlib import Path
import sys
import numpy as np
from .. import frozen, recorded, score, revision, suite
from ..simulator import Sim, deadline, inputs


def init(key):
    global sim, actor, constants
    sim=Sim()
    actor,constants=frozen.load(key)


def trial(task):
    seed,name,speed,mode=task
    x, stops=inputs(seed,name,speed)
    rows=[]
    for p in ("code","export","execution"):
        s=sim
        c=s.reset(seed,seed%4,"execution" if p=="execution" else "export",alt=mode=="alt")
        if mode=="half":
            c.ticks=8
            c.lag*=2
            s.m.opt.timestep=.0025
        assert abs(c.ticks*s.m.opt.timestep-.02)<1e-12
        pair=suite.uniform(s,x)
        initial=s.d.geom_xpos[s.w.feet,:2].copy()
        y=s.run(actor if p=="code" else "onnx", x, constants if p=="code" else None,
                stopx=10 if name=="long" else 0)
        r=score.assess(y,name,stops)
        r.update(suite.monitor(y,name,initial,s))
        r.update(task=name,vx=speed,policy=p,seed=seed,family=seed%4,mode=mode,
                 step_ms=s.m.opt.timestep*1000,lag_ms=c.lag*s.m.opt.timestep*1000,pair=pair)
        if name=="stand":
            r["windows"]=[dict(net_mm=1000*float(np.linalg.norm(z[-1,:2]-z[0,:2])),
                           path_mm=(z[:,11:13].sum(0)*1000).tolist(),
                           tilt=float(score.angles(z)[0].max())) for z in np.array_split(y,10) if len(z)]
        rows.append(revision.dual(r))
    assert len(set(r["pair"] for r in rows))==1
    return rows


def run(key,jobs):
    assert Path("experiment01/DISCLOSED.json").is_file()
    lock=json.loads(Path("experiment01/FROZEN.json").read_bytes())
    path=Path("runs")/key
    path.mkdir(exist_ok=False)
    work=[(i,t,v,m) for i in range(707000,707128)
          for t,v in (("stand",0.),("long",.16),("long",.20),("cycle",0.))
          for m in ("ref","half","alt")]
    (path/"design.json").write_text(json.dumps(dict(post_disclosure=True,id=lock["id"],cases=work)))
    counts=defaultdict(Counter)
    with ProcessPoolExecutor(jobs,initializer=init,initargs=(lock["id"],)) as pool,(path/"stats.jsonl").open("x") as f:
        for j,rows in enumerate(pool.map(trial,work)):
            for r in rows:
                c=counts["/".join(str(r[k]) for k in ("task","vx","mode","policy"))]
                c.update(dict(n=1,passed=r["success"],hard=bool(r["hard"])))
                c.update(r["hard"]+r["errors"])
                f.write(json.dumps(r,allow_nan=False)+"\n")
            if j%24==0:
                deadline()
                f.flush()
                print(j,len(work),flush=True)
    (path/"summary.json").write_text(json.dumps(counts,indent=1))


if __name__=="__main__":
    key,jobs=sys.argv[1:]
    assert key=="resolutionFinal" and __debug__
    receipt=Path("experiment01/receipts")/key
    def save(suffix,**kw):
        with receipt.with_suffix("."+suffix+".json").open("x") as f:
            json.dump(dict(time=recorded.now(),**kw),f,indent=1)
    save("start",command="review.resolution "+" ".join(sys.argv[1:]),
         branch=recorded.git("branch","--show-current"),commit=recorded.git("rev-parse","HEAD"),
         source_sha256=frozen.digest(Path(__file__)),
         uncommitted=recorded.git("status","--porcelain","--","experiment01/review/resolution.py"))
    status="exception"
    try:
        run(key,int(jobs))
        status="complete"
    finally:
        save("end",status=status)
