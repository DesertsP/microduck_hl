"""Full action-slot lifecycle. Keep the rigid body, raw outputs, bus and filters.
An additional 50 quiet ticks before the slot and 100 after it are scored separately."""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
import ctypes as ct
import json,sys,time
from concurrent.futures import ProcessPoolExecutor
from collections import defaultdict,Counter
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from . import chain, frozen, skills, skill_models, route
from .simulator import callback,Controller,deadline


def init(package):
    chain.init(package)
    for name in ("ground_pick","roulade"):
        chain.ref[name]=callback(skill_models.model(name))


def scenario(seed,name,style):
    sim,lib=chain.sim,chain.lib
    n=skills.DURATION[name]
    # Generate the entire noise and supply sequence at once.
    try:
        skill_models.DURATION[name]=n+150
        x,h=sim.prepare(seed,name,"nominal")
    finally:
        skill_models.DURATION[name]=n
    x[:,:3]=0.
    if name=="sitstand":
        x[100:200,0]=1.
    elif name=="ground_pick":
        phase=np.arange(n)*(.7/n)
        x[100:100+n,0]=np.cos(2*np.pi*phase)
        x[100:100+n,1]=np.sin(2*np.pi*phase)
    codewalk=style in ("code","cross")
    codeslot=style in ("code","mix")
    enter,leave=(50,n+200) if codeslot else (100,100+n-50*int(name=="sitstand"))
    slot=frozen.SLOTS.index(name)+1
    c=sim.c
    tick=0
    reject=None

    @Controller
    def step(p,s,o,u):
        nonlocal tick,reject
        t=tick
        tick+=1
        active=enter<=t<leave
        if (codewalk or codeslot) and t in (enter,leave):
            state=ct.cast(s,ct.POINTER(ct.c_double))
            if (state[0]!=0 or o[5]>-.97 or sum(o[k]**2 for k in range(3))>.49
                or (codeslot and t==leave and not lib.duck_finished(s))):
                reject=[t,"switch"]
                return 1
            lib.duck_reset(s)
        c.scale=1.
        if (codeslot if active else codewalk):
            c.head=c.legs=1.
            status=lib.duck_action(p,s,o,u,223,slot) if active else lib.duck_step(p,s,o,u,31)
            if status:
                reject=[t,int(ct.cast(s,ct.POINTER(ct.c_double))[9])]
                return 1
            return 0
        if active and name!="sitstand":
            c.head=c.legs=1.
        else:
            c.head,c.legs=.5,.7
        return chain.ref[name if active else "walk"](p,s,o,u)

    y=sim.run(step,x,chain.data)
    if reject:
        y=y[:-1]
    m=len(y)
    assert m>=50
    trace=sim.trace[:m]
    th=skills.angles(y)[0]
    mask=int(np.bitwise_or.reduce(y[:,15].astype(int)))
    r={"success":False,"hard":["interrupted"],"errors":[]}
    end=n+200
    if m>=end:
        a=SimpleNamespace(trace=trace[50:end])
        r=skills.metrics(a,name,y[50:end],h[50:end])
    if mask&1 and "limit" not in r["hard"]:
        r["hard"].append("limit")
    if mask&30 and "solver" not in r["hard"]:
        r["hard"].append("solver")
    if reject:
        r["hard"].append("inhibit")
    if m!=len(x):
        r["errors"].append("early")
    if max(th[:50].max(),th[end:].max(initial=0))>45:
        r["hard"].append("walk_fall")
    steady=bool(m==len(x) and th[-25:].max()<8 and y[-25:,7:9].min()>=.2
        and trace[-25:,14].max()<.2 and np.linalg.norm(y[-25:,:2]-y[-26,:2],axis=1).max()<=.015)
    if not steady:
        r["errors"].append("return")
    log=route.events(y,name,leave)
    for k,t in (("in",enter),("out",leave)):
        if t<m:
            log[k]=dict(omega=y[t,16:19].tolist(),prior_raw=y[t-1,50:64].tolist(),
              step=float(abs(y[t,64:78]-y[t-1,64:78]).max()),tilt=float(th[t]))
        else:
            log.pop(k,None)
    for limit in (10,30,45):
        t=log["t"+str(limit)]
        log["p"+str(limit)]=None if t is None else ("before" if t<enter else "entry" if t==enter
            else "slot" if t<leave else "exit" if t==leave else "after")
    log.pop("phase_peak")
    r.update(log)
    r.update(policy=style,skill=name,seed=seed,entry=enter,exit=leave,total=m,veto=reject,
        returned=steady,success=not(r["hard"] or r["errors"]),max_tilt=float(th.max()),
        over_total=int((y[:,15].astype(int)&1).sum()),jump_total=float(abs(np.diff(y[:,64:78],axis=0)).max()))
    return r


def compare(arg):
    i,name=arg
    return [scenario(i,name,k) for k in ("vel","mix","cross","code")]


def run(key,package,first,n,jobs):
    root=Path("runs")/key
    root.mkdir(exist_ok=False)
    work=[(i,name) for i in range(first,first+n) for name in route.NAMES]
    (root/"design.json").write_text(json.dumps(dict(package=package,scenes=work)))
    stats=defaultdict(Counter)
    t=time.monotonic()
    with ProcessPoolExecutor(jobs,initializer=init,initargs=(package,)) as pool,(root/"stats.jsonl").open("x") as f:
        for j,rows in enumerate(pool.map(compare,work)):
            for r in rows:
                f.write(json.dumps(r,allow_nan=False)+"\n")
                a=stats[r["skill"]+"/"+r["policy"]]
                a.update(dict(n=1,passed=int(r["success"]),steady=int(r["returned"]),veto=int(bool(r["veto"]))))
                a.update(r['hard']+r['errors'])
            if j%64==0:
                deadline()
                f.flush()
                print(j,len(work),round(time.monotonic()-t),flush=True)
    (root/"summary.json").write_text(json.dumps(stats,indent=1))


if __name__=="__main__":
    run(*sys.argv[1:3],*map(int,sys.argv[3:]))
