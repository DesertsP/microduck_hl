"""Post-disclosure diagnostics only. Fresh development individuals, fixed package."""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
from concurrent.futures import ProcessPoolExecutor
from collections import Counter, defaultdict
import time
import json
from pathlib import Path
import sys
import numpy as np
from .. import frozen, omni, recorded, score, suite
from ..simulator import Sim, deadline, inputs

COMMANDS={"f16":(.16,0,0),"f20":(.20,0,0),"back":(-.16,0,0),
          "diagL":(.14,.10,.65),"diagR":(.14,-.10,-.65)}
OFFSETS=list(range(-12,12,2))
DELAYS=[(a,b) for a in (15,20,25,30) for b in (0,20)]
POLICIES=("code","export","execution")


def init(key):
    global s,actor,p
    s=Sim()
    actor,p=frozen.load(key)


def one(task):
    seed,name,(delay,imu)=task
    cmd=COMMANDS[name]
    rows=[]
    x,_=inputs(seed,410,0.)
    for delta in OFFSETS:
        j=250+delta
        x[50:j,:3]=cmd
        x[j:,:3]=0.
        for pol in POLICIES:
            c=s.reset(seed,seed%4,"execution" if pol=="execution" else "export")
            c.lag=delay//5
            c.imu_lag=imu//20
            xx=x[:j+150]
            pair=suite.uniform(s,xx)
            y=s.run(actor,xx,p) if pol=="code" else s.run("onnx",xx)
            r=omni.assess_motion(y[:j+100],[(50,j,cmd)])
            if r["segments"] and r["segments"][0]["steps"]<4 and "steps" not in r["errors"]:
                r["errors"].append("steps")
                r["success"]=False
            mask=int(np.bitwise_or.reduce(y[:,15].astype(int)))
            fall=bool(mask&2)
            phase="before"
            if len(y)>=j:
                l,h=y[j-1,7:9]>=.2
                phase="both" if l and h else "left" if l else "right" if h else "none"
            tilt=score.angles(y)[0]
            rows.append(dict(seed=seed,family=seed%4,policy=pol,task=name,delay=delay,imu=imu,
                offset=delta,pair=pair,phase=phase,success=r["success"],errors=r["errors"],
                hard=r["hard"],stop=r["stop"],tilt=r["tilt"],slip=r["slip"],jump=r["jump"],
                fall=fall,fall_frame=len(y)-1-j if fall else None,
                ticks=len(y),full_mask=mask,extended_tilt=float(tilt.max()),
                last_tilt=float(tilt[-1]),late_unstable=bool(len(y)>j+100 and max(tilt[j+100:])>10)))
        assert len(set(r["pair"] for r in rows[-3:]))==1
    return rows


def run(key,jobs):
    assert Path("experiment01/DISCLOSED.json").is_file()
    lock=json.loads(Path("experiment01/FROZEN.json").read_bytes())
    cutoff=json.loads(Path("experiment01/clock.json").read_bytes())["end_epoch"]-1200
    path=Path("runs")/key
    path.mkdir(exist_ok=False)
    design=dict(post_disclosure=True,id=lock["id"],commands=COMMANDS,delays=DELAYS,
        offsets=OFFSETS,first=712000,n=192,policies=POLICIES,cutoff=cutoff)
    (path/"design.json").write_text(json.dumps(design,indent=1))
    counts=defaultdict(Counter)
    with ProcessPoolExecutor(jobs,initializer=init,initargs=(lock["id"],)) as pool,(path/"stats.jsonl").open("x") as f:
        for i in range(712000,712192,4):
            if time.time()>=cutoff:
                break
            work=[(z,n,d) for z in range(i,i+4) for n in COMMANDS for d in DELAYS]
            for rows in pool.map(one,work):
                for r in rows:
                    c=counts["/".join(str(r[k]) for k in ("task","delay","imu","policy"))]
                    c.update(dict(n=1,passed=r["success"],hard=bool(r["hard"]),fall3=r["fall"]))
                    c.update(r["hard"]+r["errors"])
                    f.write(json.dumps(r,allow_nan=False)+"\n")
            f.flush()
            deadline()
            print(i+4-712000, "of",192, flush=True)
    (path/"summary.json").write_text(json.dumps(counts,indent=1))


if __name__=="__main__":
    key,jobs=sys.argv[1:]
    assert key=="phaseFinal" and __debug__
    receipt=Path("experiment01/receipts")/key
    def save(suffix,**kw):
        with receipt.with_suffix("."+suffix+".json").open("x") as f:
            json.dump(dict(time=recorded.now(),**kw),f,indent=1)
    save("start",command="review.phase "+" ".join(sys.argv[1:]),
         branch=recorded.git("branch","--show-current"),commit=recorded.git("rev-parse","HEAD"),
         source_sha256=frozen.digest(Path(__file__)),
         uncommitted=recorded.git("status","--porcelain","--","experiment01/review/phase.py"))
    status="exception"
    try:
        run(key,int(jobs))
        status="complete"
    finally:
        save("end",status=status)
