"""Non-scoring engineering diagnostics after public disclosure. No tuning.
Run with python -m experiment01.review.exposure KEY {stick|imu} JOBS.
"""
import os
os.environ["OPENBLAS_NUM_THREADS"] = "1"
import hashlib
import sys
import json
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
from collections import Counter, defaultdict
import numpy as np
from .. import frozen, drives, omni, joystick, score, recorded
from ..simulator import inputs, rotation, deadline
from ..drive_engine import Bench


def initialize(key):
    global s, ctrl, constants
    s = Bench()
    ctrl, constants = frozen.load(key)


def sequence(seed):
    # An extra 4.1 s cold entry, then 12 times 10 s without resets.
    x, _ = inputs(seed, 6205, 0.)
    segments = []
    commands = [
        ((.16,0,0),(-.16,0,0)),
        ((0,.14,0),(0,0,-1.2)),
        ((.16,.10,.75),(-.14,-.09,-.65)),
        ((0,0,-1.),(0,0,1.)),
        ((.23,.125,0),(0,-.14,0)),
        ((-.12,0,0),(.20,0,0)),
    ]
    rng = np.random.default_rng([seed, 89101])
    for j, k in enumerate([*rng.permutation(6), *rng.permutation(6)]):
        t = 205 + j*500
        sign = (1 if seed % 2 else -1) * (1 if j<6 else -1)
        for (a,b),(u,v,w) in zip(((t,t+200),(t+200,t+400)),commands[k]):
            c = (u, v*sign, w*sign)
            x[a:b,:3] = c
            segments.append((a,b,c))
    return x,segments


def one(task):
    seed, mode, world, settings = task
    if mode == "stick":
        x, segments = sequence(seed)
    elif mode == "short":
        x, segments = inputs(seed,"short",.12)
    else:
        x, segments = omni.generate(seed, mode)
    rows=[]
    for policy in ("code","export","execution"):
        h = drives.configure(s, seed, settings if mode=="stick" else {}, len(x))
        if mode!="stick":
            s.c.rotation[:] = rotation(np.deg2rad(settings)).ravel()
        dig=hashlib.sha256(bytes(s.c)+x.tobytes())
        for a in [s.m.body_mass,s.m.body_inertia,s.m.body_ipos,s.m.jnt_range,
                  s.d.qpos,s.d.qvel,*s.attached[:3]]:
            dig.update(a.tobytes())
        if policy=="execution":
            s.c.head,s.c.legs=.5,.7
        y = s.run(ctrl,x,constants) if policy=="code" else s.run("onnx",x)
        if mode=="short":
            r=score.assess(y,"short")
        elif mode=="stick":
            r=joystick.results(y,segments)
            r.update(drives.summarize(y,h))
            r["stops"]=[z["stop"] for z in r["segments"] if "stop" in z]
            if r["stop"] is not None:
                r["stops"].append(r["stop"])
            r["complete"]=len(y)==len(x)
        else:
            r=omni.assess_motion(y,segments)
        r.update(seed=seed, family=seed%4, policy=policy, task=mode, world=world,
                 pair=dig.hexdigest(), stage=int(s.state[0]), reason=int(s.state[9]),
                 raw_peak=float(abs(np.diff(y[:,64:78],axis=0)).max(initial=0)))
        rows.append(r)
    assert len({r["pair"] for r in rows})==1
    return rows


def run(key,kind,jobs):
    if kind=="stick":
        base=drives.cases()
        worlds={k:base[k] for k in ("nominal","joint_mix","mixedFault","jitter","rampFloor",
                                     "ankleMount-1","ankleMount+1","warm20")}
        tasks=["stick"]
        start=705000
    else:
        assert kind=="imu"
        worlds={"aligned":[0,0,0]}
        for axis in range(2):
            for angle in (-6,-3,-1,1,3,6):
                a=[0,0,0]
                a[axis]=angle
                worlds[("roll","pitch")[axis]+f"{angle:+}"]=a
        tasks=["short","pivot","reverse"]
        start=706000
    path=Path("runs")/key
    path.mkdir(exist_ok=False)
    lock=json.loads(Path("experiment01/FROZEN.json").read_bytes())
    assert Path("experiment01/DISCLOSED.json").is_file()
    work=[(i,t,n,v) for i in range(start,start+128) for t in tasks for n,v in worlds.items()]
    design=dict(id=lock["id"],worlds=worlds,tasks=tasks,start=start,n=128,post_disclosure=True)
    (path/"design.json").write_text(json.dumps(design,indent=1))
    totals=defaultdict(Counter)
    with ProcessPoolExecutor(jobs, initializer=initialize,initargs=(lock["id"],)) as pool, (path/"stats.jsonl").open("x") as f:
        for j,rows in enumerate(pool.map(one,work)):
            for r in rows:
                c=totals["/".join(r[k] for k in ("task","world","policy"))]
                c.update({"n":1,"pass":r["success"],"hard":bool(r["hard"]),"full":r.get("complete",False)})
                c.update(r["hard"]+r["errors"])
                f.write(json.dumps(r,allow_nan=False)+"\n")
            if j%64==0:
                deadline()
                f.flush()
                print(j,len(work),flush=True)
    (path/"summary.json").write_text(json.dumps(totals,indent=1))


if __name__=="__main__":
    key,kind,jobs=sys.argv[1:]
    assert key==kind+"Exposure" and __debug__
    receipt=Path("experiment01/receipts")/key
    def save(suffix,**kw):
        with receipt.with_suffix("."+suffix+".json").open("x") as f:
            json.dump(dict(time=recorded.now(),**kw),f,indent=1)
    save("start",command="review.exposure "+" ".join(sys.argv[1:]),
         branch=recorded.git("branch","--show-current"),commit=recorded.git("rev-parse","HEAD"),
         source_sha256=frozen.digest(Path(__file__)),
         uncommitted=recorded.git("status","--porcelain","--","experiment01/review/exposure.py"))
    status="exception"
    try:
        run(key,kind,int(jobs))
        status="complete"
    finally:
        save("end",status=status)
