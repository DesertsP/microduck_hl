"""Separate field-inspired stress tests. No official seeds, changes or ranking."""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
from concurrent.futures import ProcessPoolExecutor
from collections import Counter,defaultdict
import json, hashlib, sys, time
from pathlib import Path
import numpy as np
from .. import frozen, drives, joystick, score, recorded, suite
from ..simulator import inputs, deadline
from . import exposure
from ..drive_engine import Bench


def init(name):
    global s,actor,p,samples,median
    s=Bench()
    actor,p=frozen.load(name)
    docs=json.loads(Path("experiment01/evidence/historical.json").read_bytes())
    samples=np.array([r["stationary"]["gyro"] for r in docs if r.get("still",0)>=5])
    assert samples.shape==(54,3)
    median=np.median(samples,axis=0)


def conditions(mode):
    cases=drives.cases()
    if mode=="pose":
        return {k:v for k,v in cases.items() if k=="nominal" or "zero" in v or "bias" in v}
    return {k+"-"+g+"-"+pace:(cases[k],g,pace)
        for k in ("nominal","mixedFault")
        for g in ("zero","median","record","negative")
        for pace in ("regular","fast")}


def series(seed,cfg):
    settings,bias,pace=cfg
    x,segments=exposure.sequence(seed)
    if pace=="fast":
        # Preserve order and hold windows. Vary just the high diagonal's longitudinal component.
        for j,(a,b,cmd) in enumerate(segments):
            if cmd[0]==.23:
                segments[j]=(a,b,(.298,*cmd[1:]))
                x[a:b,0]=.298
        assert sum(cmd[0]==.298 for a,b,cmd in segments)==2
    vec={"zero":np.zeros(3),"record":samples[(seed-715000)%54],
        "negative":-median,"median":median}[bias]
    x[:,10:13]+=vec
    return settings,x,segments,vec.tolist()


def one(task):
    seed,mode,key,cfg=task
    if mode=="pose":
        settings=cfg
        x,_=inputs(seed,205,0.)
    else:
        settings,x,segments,vec=series(seed,cfg)
    rows=[]
    for label in ("code","export","execution"):
        h=drives.configure(s,seed,settings,len(x))
        if label=="execution":
            s.c.head,s.c.legs=.5,.7
        dig=hashlib.sha256(suite.uniform(s,x).encode())
        for arg in s.attached[:3]:
            dig.update(arg.tobytes())
        y=s.run(actor,x,p) if label=="code" else s.run("onnx",x)
        t=len(y)
        lo,hi=np.array(s.c.low),np.array(s.c.high)
        assert np.all(y[:,78:92]>=lo) and np.all(y[:,78:92]<=hi)
        if mode=="pose":
            mask=int(np.bitwise_or.reduce(y[:,15].astype(int)))
            tilt,_=score.angles(y)
            q=s.d.qpos[7::2]+s.d.qpos[8::2]
            shift=s.attached[0][5]
            reached=t==205
            assert len(q)==14
            gap=np.maximum(lo-q,q-hi)
            ok=bool(reached and not mask and max(tilt)<=12 and max(tilt[-50:])<=4 and
                    max(score.dist(y[:,:2]))<=.05 and score.sliding(y)<=.05 and (y[-25:,7:9]>=.2).all())
            r=dict(success=ok,complete=reached,ticks=t,errors=[],
                hard=[z for i,z in enumerate(["limit","fall","support","solver","invalid"]) if mask&(1<<i)],
                shift=shift.tolist(),q=q.tolist(),initial_raw=y[0,50:64].tolist(),initial_req=y[0,64:78].tolist(),
                target=y[-1,78:92].tolist(),stance_m=y[-1,:3].tolist(),
                final_tilt=float(tilt[-1]),tilt=float(max(tilt)),slip=score.sliding(y),
                final_beyond_request_range=float(max(0.,max(gap))),excess=float(abs(y[:,64:78]-y[:,78:92]).max()))
        else:
            r=joystick.results(y,segments)
            r.update(gyro=vec,complete=t==len(x))
            wins=[u["stop"] for u in r.pop("segments") if "stop" in u]
            if r["stop"]!=None:
                wins.append(r["stop"])
            r["worst_stop"]=max(wins,default=None)
            r["stops"]=len(wins)
            r["final_y"]=float(y[-1,1])
            r["yaw"]=float(np.degrees(score.angles(y)[1][-1]))
        r.update(seed=seed,family=seed%4,task=mode,world=key,policy=label,pair=dig.hexdigest())
        rows.append(r)
    assert len({r["pair"] for r in rows})==1
    return rows


def run(key,mode,jobs):
    assert Path("experiment01/DISCLOSED.json").is_file()
    lock=json.loads(Path("experiment01/FROZEN.json").read_bytes())
    cutoff=json.loads(Path("experiment01/clock.json").read_bytes())["end_epoch"]-1040
    folder=Path("runs")/key
    folder.mkdir(exist_ok=False)
    worlds=conditions(mode)
    first,n,chunk=(714000,128,8) if mode=="pose" else (715000,216,4)
    design=dict(post_disclosure=True,id=lock["id"],worlds=worlds,first=first,n=n,cutoff=cutoff,
        historical_sha256=frozen.digest(Path("experiment01/evidence/historical.json")))
    (folder/"design.json").write_text(json.dumps(design,indent=1))
    counts=defaultdict(Counter)
    with ProcessPoolExecutor(jobs,initializer=init,initargs=(lock["id"],)) as pool,(folder/"stats.jsonl").open("x") as f:
        for i in range(first,first+n,chunk):
            if time.time()>=cutoff:
                break
            batch=[(z,mode,k,v) for z in range(i,i+chunk) for k,v in worlds.items()]
            for rows in pool.map(one,batch):
                for r in rows:
                    c=counts[r["world"]+"/"+r["policy"]]
                    c.update(dict(n=1,passed=r["success"],full=r['complete'],hard=bool(r["hard"])))
                    c.update(r["hard"]+r["errors"])
                    f.write(json.dumps(r,allow_nan=False)+"\n")
            f.flush()
            deadline()
            print(i+chunk-first,n,flush=True)
    (folder/"summary.json").write_text(json.dumps(counts,indent=1))


if __name__=="__main__":
    key,mode,jobs=sys.argv[1:]
    assert key==mode+"Final" and mode in ("pose","gyro") and __debug__
    receipt=Path("experiment01/receipts")/key
    def save(suffix,**kw):
        with receipt.with_suffix("."+suffix+".json").open("x") as f:
            json.dump(dict(time=recorded.now(),**kw),f,indent=1)
    save("start",command="review.offsets "+" ".join(sys.argv[1:]),
         branch=recorded.git("branch","--show-current"),commit=recorded.git("rev-parse","HEAD"),
         source_sha256=frozen.digest(Path(__file__)),
         uncommitted=recorded.git("status","--porcelain","--","experiment01/review/offsets.py"))
    status="exception"
    try:
        run(key,mode,int(jobs))
        status="complete"
    finally:
        save("end",status=status)
