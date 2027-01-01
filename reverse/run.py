"""Paired offline reverse experiments. Run as python -B -m reverse.run dev."""
import os
for key in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS"):
    os.environ[key]="1"
import hashlib,json,gzip,itertools,subprocess,time,sys,multiprocessing as mp
from pathlib import Path
import numpy as np
from experiment01.score import angles,support
from terrain.bench import Bench,contact,physical,inputs,runscore
from .lab import KNOBS,ROOT,install,source

SPEEDS=(19,20,21,25,30,34,35,36,39,40,41,55,80,110,144,145,146,160,230)
SPECIAL=("push","jitter","tap","mixL","mixR","return","returnLight","L","R","sideL","sideR","wideL","wideR")
CORE=(21,34,36,41,80,160,"jitter","push","mixL","mixR","return","returnLight")
def plan(batch):
    def panel(start,n,tasks,kinds,stress=("base",)):
        return itertools.product(range(start,start+n),tasks,kinds,stress)
    if batch=="dev":
        yield from panel(9900000,10,(25,34,36,41,80,160,"jitter","push","mixL","return"),("wood","mat"))
        yield from panel(9900010,6,(34,36,80,160,"jitter","return"),("wood",),("combo",))
    elif batch=="refine":
        yield from panel(9900100,16,(25,34,36,41,80,160,"jitter","push","mixR","return"),("wood","mat"))
        yield from panel(9900116,8,(34,36,80,"jitter","return"),("wood",),("combo",))
    elif batch=="test":
        yield from panel(9901000,32,(*SPEEDS,*SPECIAL),("wood",))
        yield from panel(9901000,24,CORE,("mat","enter"))
        yield from panel(9901040,12,(34,36,80,160,"jitter","return","returnLight"),("wood","mat"),
                         ("base","bus","zero","weak","combo"))
    else:raise ValueError(batch)

def command(seed,task):
    # All commands in the body frame. Sensor noise fixed by seed and length.
    start=50
    pieces=[(200,(-.08,0.,0.))]
    if isinstance(task,int):
        pieces=[(200,(-task*.001,0.,0.))]
    elif task=="tap":
        pieces=[(40,(-.08,0.,0.))]
    elif task in ("return","returnLight"):
        pieces=[(125,(-.12 if task=="return" else -.034,0.,0.)),(125,(.16,0.,0.))]
    elif task in ("mixL","mixR"):
        sign=1 if task=="mixL" else -1
        pieces=[(200,(-.08,.04*sign,.45*sign))]
    elif task in ("L","R"):
        # Preload the stance with a real lateral step; no resets.
        pieces=[(125,(0.,.12 if task=="L" else -.12,0.)),(125,(-.08,0.,0.))]
        start+=125
    elif task in ("sideL","sideR","wideL","wideR"):
        ay=.039 if task.startswith("side") else .041
        pieces=[(200,(-.036,ay if task.endswith("L") else -ay,0.))]
    elif task not in ("jitter","push"):raise ValueError(task)
    x,_=inputs(seed,150+sum(t for t,v in pieces),0.,noise=True)
    spans=[]
    i=50
    for t,v in pieces:
        x[i:i+t,:3]=v
        if task=="push":x[i:i+t,0]=-np.minimum(.16,.002*np.arange(1,t+1))
        if task=="jitter":x[i:i+t,0]=-.035+.003*np.sin(np.arange(t)*2*np.pi/9)
        spans.append((i,i+t,tuple(x[i:i+t,:3].mean(axis=0))))
        i+=t
    end=next(e for s,e,c in spans if s==start)
    return x,spans,start,end

def rollout(seed,task,kind,stress,actor):
    b=lab
    x,spans,i,j=command(seed,task)
    sim=b.sim
    contact.restore(sim)
    c=sim.reset(seed,seed%4,"export")
    # Reverse travels along -x; invert boundary and orientation.
    cfg,z=physical(seed,"back","exit" if kind=="enter" else kind,stress)
    if kind=="enter":cfg[2]*=-1
    if stress in ("weak","combo"):
        # One-leg extra friction is distinct from reduced supply.
        first=9 if (seed//4)%2 else 0
        for k in range(first,first+5):c.fr[k]*=1.1
    drops=np.zeros(len(x))
    if stress in ("bus","combo"):
        rng=np.random.default_rng([seed,111])
        drops[i+rng.integers(0,50,2)]=1.
    aux=np.zeros((len(x),4))
    sim.lib.set_lab(*(v.ctypes.data for v in (cfg,drops,z,aux)))
    full=sim.run(b.policies[actor],x,b.rt.params)
    if not np.isfinite(full).all() or np.any(full[:,15].astype(int)&8):raise RuntimeError("solver")
    y=full
    if int(full[-1,15])&16:
        y=full[:-1].copy()
        y[-1,15]=int(y[-1,15])|16
    row=runscore(y,"omni",spans,x,aux,drops)
    n=len(y)
    tilt,yaw=angles(y)
    local=np.diff(y[:,0]+1j*y[:,1])*np.exp(-.5j*(yaw[1:]+yaw[:-1]))
    side=support(y)[i:j]
    valid=np.flatnonzero(side)
    swaps=valid[1:][np.diff(side[valid])!=0]
    def dist(s,e):
        return None if n<e else float(local[s-1:e-1].real.sum())
    def peak(a):
        return float(a.max()) if a.size else None
    back=dist(i,j)
    post=dist(j,j+125) if task in ("return","returnLight") else None
    first=peak(abs(y[i,64:78]-y[i-1,64:78])) if n>i else None
    uplift=bool(row["fall"] and n>i and len(swaps)<2 and n<=j)
    row.update(seed=seed,task=task,kind=kind,stress=stress,actor=actor,
        lag=int(c.lag*5),imu=int(c.imu_lag*20),start=i,commanded_m=float(x[i:j,0].sum()*.02),
        back_m=back,back_v=None if back is None else back/(.02*(j-i)),post_m=post,
        first_side=int(side[valid[0]]) if valid.size else None,swaps=len(swaps),
        first_switch_s=float((swaps[0]+1)*.02) if swaps.size else None,
        second_switch_s=float((swaps[1]+1)*.02) if len(swaps)>1 else None,
        fall_first2=uplift,early_tilt=peak(tilt[i:min(i+75,j)]),first_jump=first,
        post_tilt=peak(tilt[j:j+125]) if task in ("return","returnLight") else None,
        drop_schedule=np.flatnonzero(drops).tolist(),trajectory=hashlib.sha256(full).hexdigest(),
        surface=cfg.tolist())
    return row

def init(names):
    global lab,actors,libs
    lab=Bench(adaptive=False)
    actors=names
    libs=[install(lab,name) for name in names if name!="code"]

def job(case):
    return [rollout(*case,a) for a in actors]

def main(batch,workers=4):
    dest=Path("runs/reverse")/batch
    if batch=="refine":names=["code","fast","short","micro","light"]
    elif batch=="dev":raise ValueError("Historical dev requires the cc1f902 sources")
    else:names=["code",json.loads((ROOT/"choice.json").read_text())["name"]]
    jobs=list(plan(batch))
    assert len(set(jobs))==len(jobs)
    dest.mkdir(parents=True,exist_ok=False)
    design=dict(batch=batch,head=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
        actors=names,cases=jobs,start=time.time(),compiled={a:hashlib.sha256(source(a).encode()).hexdigest() for a in names if a!="code"},
        sources={p.as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in map(Path,["reverse/run.py","reverse/lab.py","reverse/reverse.c","terrain/bench.py","terrain/contact.py","policies/night01_main/controller.c","policies/night01_main/constants.bin"])})
    (dest/"design.json").write_text(json.dumps(design,separators=(',',':'))+"\n",encoding="ascii")
    out=dest/"stats.jsonl.gz"
    with gzip.open(out,"xt",encoding="ascii",newline="\n") as f:
        with mp.get_context("spawn").Pool(workers,init,(names,)) as pool:
            for j,rows in enumerate(pool.imap(job,jobs,chunksize=2)):
                for row in rows:f.write(json.dumps(row,separators=(',',':'),allow_nan=False)+"\n")
                if j%100==0:print(j,len(jobs),flush=True)
    end=dict(n=len(jobs)*len(names),elapsed=time.time()-design["start"],gzip=hashlib.sha256(out.read_bytes()).hexdigest())
    (dest/"complete.json").write_text(json.dumps(end)+"\n",encoding="ascii")
    print(end)

if __name__=="__main__":main(sys.argv[1])
