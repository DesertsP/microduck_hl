"""V2. Independent paired rollouts. Run one source with one or more 12-gain sets.
All inputs for the intervention are on the controller side of the existing ABI.
"""
import os
for key in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
    os.environ[key] = "1"

import argparse
import ctypes as ct
import gzip
import hashlib
import itertools
import json
import multiprocessing as mp
import platform
import re
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path

import numpy as np
import mujoco

from experiment01.score import support, switches
from terrain import bench, panel, gate
from sim.native import PKG, compile_text, verify

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs/v2"
TASKS = "short14 short20 short30 turnL turnR".split()
KINDS = "wood mat enter exit split splitR patch".split()
BASE = (PKG / "controller.c").read_text(encoding="utf8")
ZERO = BASE + """
/* Risk readout, no change to the command or gates. */
API void tune(const double *k){ (void)k; }
API int adaptive(const double*p,double*s,const double*o,double*u){
    int ret=control(p,s,o,u);
    if(!ret && s[0]==NORMAL){
        double d=o[3]+.07*(o[2]*o[4]-o[1]*o[5]);
        s[3801]+=.18*(d-s[3801]);
    }
    return ret;
}
"""

def sha(b):
    return hashlib.sha256(b).hexdigest()

def encode(data):
    return json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",",":")).encode()

def put(path, data):
    with path.open("xb") as f:
        f.write(encode(data)+b"\n")

def cases(which, start, count):
    if which == "main":
        return itertools.product(range(start,start+count),TASKS,KINDS,["base"])
    if which in ("stresses","forward"):
        return ((s-9700000+start,t,k,f) for s,t,k,f in panel.suite(which))
    raise ValueError(which)

def install(b, src):
    b.ctrl=ct.CDLL(str(compile_text("v2ctrl", src)))
    b.ctrl.tune.argtypes=[ct.c_void_p]
    b.ctrl.tune.restype=None
    b.policies["adaptive"]=b.ctrl.adaptive

def crossing(y, aux, kind):
    """Supplementary crossing evidence; the frozen motion grade stays untouched."""
    if kind not in ("enter","exit"):
        return {}
    loaded=y[:,7:9]>.2
    new=aux[:len(y),:2]>.5
    if kind=="exit":
        new=~new
    dst=(loaded & new).any(axis=1)
    src=(loaded & ~new).any(axis=1)
    origin=np.flatnonzero(src)
    target=np.flatnonzero(dst & (np.arange(len(y))>(origin[0] if len(origin) else len(y))))
    arr=int(target[0]) if len(target) else None
    steps=0 if arr is None else switches(support(y)[arr:])
    return dict(ordered=arr is not None,arrival=arr,after_steps=steps,ended_across=bool(dst[-1] and not src[-1]))

# Called only by the evaluator, after the full controller rollout.
def metrics(y,mode,segments,x,aux,events):
    r=base_score(y,mode,segments,x,aux,events)
    r.update(crossing(y,aux,material))
    if "ordered" in r:
        r["cross_complete"]=bool(r["success"] and r["ordered"] and r["after_steps"] and r["ended_across"])
    # The input is held on an event, so do not infer an observation on those frames.
    r["gross_m"]=float(np.linalg.norm(y[-1,:2]-y[0,:2]))
    r["peak_pitch_obs"]=float(np.max(np.abs(y[:,19])))
    r["settled"]=bool(len(y)>=26 and (y[-25:,7:9]>=.2).all() and
                      np.max(np.linalg.norm(y[-25:,:2]-y[-26,:2],axis=1))<=.01)
    r["request_peak"]=np.max(np.abs(y[:,64:78]-y[:,78:92]),axis=0).tolist()
    if mode in ("long","short","cycle"):
        r["yaw95"]=float(np.percentile(abs(np.degrees(bench.score.angles(y)[1])),95))
    if mode=="cycle":
        distances=[float(np.linalg.norm(y[j:j+100,:2]-y[j-1,:2],axis=1).max())
                   for _,j,end,_ in segments if len(y)>=end]
        r.update(completed_cycles=len(distances),brake95_mm=float(np.percentile(distances,95)*1000) if distances else None)
    return r

base_score=bench.runscore

def initialize(src, variants, model, extended):
    global sim, conf, is_panel
    conf=variants
    is_panel=extended
    bench.runscore=metrics
    if extended:
        if model:
            raise ValueError("No references on supplementary panel")
        bench.commands=panel.joystick
        bench.source=panel.source
        sim=panel.Panel()
    else:
        sim=bench.Bench(model,False)
    if src:
        install(sim,src)

def work(item):
    global material
    s,task,material,stress=item
    out=[]
    for name,k in conf.items():
        r=sim.run(*item,actor=name if k is None else "adaptive",knobs=k)
        r["actor"]=name
        r["voltage"]=float(sim.sim.c.voltage)
        r["vel_lag"]=int(sim.sim.c.vel_lag)
        r["drop_coeff"]=float(sim.sim.c.drop)
        r["saturation"]=int(np.sum(sim.sim.state[800:814]))
        out.append(r)
    return out

def begin(name, jobs, variants, src=None, workers=8, model=None, extended=False, label="development", args=None):
    jobs=list(jobs)
    if not re.fullmatch("[a-zA-Z0-9_-]+",name) or not jobs or len(set(jobs))!=len(jobs):
        raise ValueError("unsafe name, empty or repeated jobs")
    if "code" not in variants or variants["code"] is not None:
        raise ValueError("missing unmodified q09")
    if any((k is None)!=(v in ("code","export","execution")) for v,k in variants.items()):
        raise ValueError("invalid actor")
    if any(k is not None and (not src or len(k)!=12 or not np.isfinite(k).all()) for k in variants.values()):
        raise ValueError("invalid knobs or source")
    if bool(model)!=({"export","execution"}<=variants.keys()):
        raise ValueError("need both reference profiles if supplying model")
    if label!="frozen" and any(not 9610000<=c[0]<9670000 for c in jobs):
        raise ValueError("isolated seeds")
    if label=="frozen":
        frozen=json.loads((ROOT/"v2/final/freeze.json").read_bytes())
        if not (src and sha(src.encode())==frozen["source"] and variants.get(frozen["actor"])==frozen["knobs"]):
            raise ValueError("controller differs from freeze")
        if sha((ROOT/"v2/PROTOCOL.md").read_bytes())!=frozen["protocol"]:
            raise ValueError("protocol changed")
        panel_name={"final_main":"main","final_stress":"stresses","final_forward":"forward"}.get(name)
        if not panel_name or bool(model)!=(panel_name=="main") or extended!=(panel_name!="main"):
            raise ValueError("wrong suite or reference profiles")
        if jobs!=list(cases(panel_name,9780000,128)) or [a for a,v in variants.items() if v is not None]!=[frozen["actor"]]:
            raise ValueError("frozen experiment must be complete and unique")
    manifest=verify()
    if model:
        bench.reference.runtime(model)
    if src:
        compile_text("v2ctrl",src)
    folder=OUT/name
    folder.mkdir(parents=True,exist_ok=False)
    if src:
        (folder/"source.c").write_bytes(src.encode())
    version=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip()
    files=[Path(__file__),Path(bench.__file__),Path(panel.__file__),ROOT/"terrain/contact.py",
           ROOT/"sim/frozen_env.py",ROOT/"experiment01/score.py",ROOT/"experiment01/revision.py"]
    design=dict(batch=name,version=version,stage=label,start=time.time(),source={f.relative_to(ROOT).as_posix():sha(f.read_bytes()) for f in files},
                controller=sha(src.encode()) if src else None,baseline=manifest[1]["sha256"],
                velstand=manifest[2]["model/policy.onnx"] if model else None,
                platform=[platform.system(),platform.machine(),platform.python_version(),np.__version__,mujoco.__version__],
                cases=jobs,variants=variants,workers=workers,reference=bool(model),extended=extended,args=args)
    put(folder/"design.json",design)
    total=Counter()
    digest=hashlib.sha256()
    with (folder/"stats.jsonl").open("xb") as f:
        with mp.get_context("spawn").Pool(workers,initialize,(src,variants,model,extended)) as pool:
            for j,group in enumerate(pool.imap(work,jobs,chunksize=1 if extended else 2)):
                for r in group:
                    name=r["actor"]
                    total.update({name+"/n":1,name+"/pass":int(r["success"]),name+"/fall":int(r["fall"])})
                    b=encode(r)+b"\n"
                    f.write(b)
                    digest.update(b)
                if j%16==0:
                    f.flush()
    end=dict(elapsed_s=time.time()-design["start"],totals=total,sha256=digest.hexdigest(),
             design_sha256=sha((folder/"design.json").read_bytes()))
    put(folder/"complete.json",end)
    print(folder.name,round(end["elapsed_s"],2),total,flush=True)
    return folder

def main():
    p=argparse.ArgumentParser()
    p.add_argument("batch")
    p.add_argument("--suite",default="main",choices=["main","stresses","forward"])
    p.add_argument("--start",type=int,default=9610000)
    p.add_argument("--count",type=int,default=8)
    p.add_argument("--workers",type=int,default=8)
    p.add_argument("--model",type=Path)
    p.add_argument("--source",type=Path)
    p.add_argument("--variants",type=Path)
    p.add_argument("--frozen",action="store_true")
    a=p.parse_args()
    if bool(a.source)!=bool(a.variants):
        raise ValueError("source and variants required together")
    src=a.source.read_text(encoding="utf8") if a.source else ZERO
    cfg=json.loads(a.variants.read_bytes(),object_pairs_hook=gate.unique) if a.variants else {"shadow":[0.]*12}
    if set(cfg)&{"code","export","execution"}:
        raise ValueError("reserved name")
    cfg={"code":None,**cfg}
    if a.model:
        cfg.update(export=None,execution=None)
    args=[x if sys.argv[i-1]!="--model" else "<model>" for i,x in enumerate(sys.argv[1:],1)]
    begin(a.batch,cases(a.suite,a.start,a.count),cfg,src,a.workers,a.model,a.suite!="main",
          "frozen" if a.frozen else "development",args)

if __name__=="__main__":
    main()
