"""Offline experimental dispatch. Separate from the sealed main."""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
from pathlib import Path
import ctypes as ct
import numpy as np
from concurrent.futures import ProcessPoolExecutor
from collections import Counter,defaultdict
import json,sys
from .. import drives, frozen, joystick, score, omni, revision,suite
from ..build import compile_c
from ..drive_engine import Bench
from ..simulator import inputs,deadline
from .rescue_fit import start,end
from . import exposure

def build():
    pack=Path("experiment01/release/night01_main")
    fit=Path("runs/rescueFit")
    assert frozen.digest(fit/"coeff.bin")==json.loads((fit/"summary.json").read_bytes())["digest"]
    coeff=np.fromfile(fit/"coeff.bin","<f8")
    assert len(coeff)==4368
    text=(pack/"controller.c").read_text(encoding="ascii")
    text+="\nstatic const double feedback[4368]={\n"+",\n".join(format(v,'.17g') for v in coeff)+"};\n"
    text+=Path("experiment01/review/rescue.h").read_text(encoding="ascii")+"\n"
    for mode in range(19):
        text+=f"API int test{mode}(const double*p,double*s,const double*o,double*u){{return assist(p,s,o,u,HEALTH,{mode});}}\n"
    import hashlib
    src=Path("runs/build")/("rescue_"+hashlib.sha256(text.encode()).hexdigest()[:12]+".c")
    if not src.exists():
        with src.open("x",encoding="ascii",newline="\n") as f:f.write(text)
    assert src.read_text(encoding="ascii")==text
    return src,compile_c(src)

def init(lib):
    global dll,s,raw,p,worlds
    dll=ct.CDLL(str(Path(lib).resolve()))
    s=Bench()
    raw,p=frozen.load("night01_main")
    worlds=drives.cases()

def one(task):
    seed,kind,speed,cmd,setting,lag,imu,offset,actors=task
    if kind=="phase":
        j=250+offset
        x,_=inputs(seed,j+150,0.)
        x[50:j,:3]=cmd
    elif kind=="stick":
        x,segments=exposure.sequence(seed)
    elif kind.startswith("omni-"):
        x,segments=omni.generate(seed,kind[5:])
    else:
        x,segments=inputs(seed,kind,speed)
    rows=[]
    for name in actors:
        h=drives.configure(s,seed,worlds[setting],len(x))
        if lag:
            s.c.lag=lag
            s.c.imu_lag=imu
        if name=="execution":
            s.c.head,s.c.legs=.5,.7
        import hashlib
        tag=hashlib.sha256(suite.uniform(s,x).encode())
        for a in s.attached[:3]:tag.update(a.tobytes())
        actor=(raw if name=="code" else "onnx" if name in ("export","execution") else getattr(dll,"test"+str(name)))
        y=s.run(actor,x,p,stopx=10 if kind=="long" else 0.)
        if kind=="phase":
            r=omni.assess_motion(y[:j+100],[(50,j,cmd)])
            if r["segments"] and r["segments"][0]["steps"]<4 and "steps" not in r["errors"]:
                r["errors"].append("steps")
                r["success"]=False
            r.pop("segments")
            hit=np.flatnonzero(y[:,15].astype(int)&2)
            r["phase"]=int(y[j-1,7]>=.2)+2*int(y[j-1,8]>=.2) if len(y)>=j else -1
            r["fall_time"]=int(hit[0])-j if len(hit) else None
            r["extended_hard"]=int(np.bitwise_or.reduce(y[:,15].astype(int)))
            r["stable3"]=bool(len(y)==j+150 and np.all(y[-25:,7:9]>=.2) and score.angles(y[-25:])[0].max()<8. and score.dist(y[-25:,:2]-y[-26,:2]).max()<=.01)
        elif kind=="stick" or kind.startswith("omni-"):
            r=joystick.results(y,segments)
            r.pop("segments")
        else:
            r=score.assess(y,kind,segments)
            if kind=="long":r=revision.dual(dict(r,task="long"))
        r.update(seed=seed,family=seed%4,policy=str(name),task=kind,vx=speed,cmd=cmd,world=setting,offset=offset,
            delay=int(s.c.lag),imu=int(s.c.imu_lag),pair=tag.hexdigest(),frames=len(y),
            max_jump=float(abs(np.diff(y[:,64:78],axis=0)).max(initial=0)),
            interventions=int(s.state[3304]),fall=bool(np.any(y[:,15].astype(int)&2)))
        if name in ("code",0):
            r["digest"]=hashlib.sha256(y).hexdigest()
        rows.append(r)
    assert len(set(r["pair"] for r in rows))==1
    if 0 in actors and "code" in actors:assert rows[actors.index(0)]["digest"]==rows[actors.index("code")]["digest"]
    return rows

def phase(seed,actors):
    cmds=[(.16,0,0),(.2,0,0),(-.16,0,0),(.14,.1,.65),(.14,-.1,-.65)]
    rng=np.random.default_rng([seed,345])
    d=int(rng.integers(-13,14))
    for i,c in enumerate(cmds):
        yield seed,"phase",c[0],c,"nominal",6,1,d,actors
        if i in (0,2,3,4):
            yield seed,"phase",c[0],c,"nominal",3,0,d,actors
    for idx,w in enumerate(("jitter","ankleMount-1","LLoadWeak","RLoadWeak","mixedFault","warm20","lowSagFloor")):
        c=cmds[(idx+seed)%5]
        yield seed,"phase",c[0],c,w,0,0,d,actors


def plan(key):
    if key=="rescueScan":
        for i in range(721000,721096):
            yield from phase(i,["code",*range(19)])
    else:raise ValueError(key)


def run(key,jobs):
    folder=start(key,"review.rescue "+" ".join(sys.argv[1:]))
    src,lib=build()
    work=list(plan(key))
    (folder/"design.json").write_text(json.dumps(dict(source=frozen.digest(src),cases=work)))
    counts=defaultdict(Counter)
    with ProcessPoolExecutor(jobs,initializer=init,initargs=(str(lib),)) as pool, (folder/"stats.jsonl").open("x") as f:
        for i,rows in enumerate(pool.map(one,work)):
            for r in rows:
                c=counts[r["policy"]]
                c.update(dict(n=1,passed=r["success"],fall=r["fall"],hard=bool(r["hard"]),active=r["interventions"]>0))
                c.update(r["errors"])
                f.write(json.dumps(r,allow_nan=False)+"\n")
            if i%128==0:deadline();f.flush();print(i,len(work),flush=True)
    (folder/"summary.json").write_text(json.dumps(counts,indent=1))
    end(key)


if __name__=="__main__":
    assert __debug__
    run(sys.argv[1],int(sys.argv[2]))
