"""One new three-way examination. No selection or controller modifications inside a run."""
from . import run as r
from .join import compose
from v2.regress import harness as host, audit
from rr.switch import command
from unittest.mock import patch
from contextlib import nullcontext
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import argparse,gzip,json,hashlib,subprocess,time,multiprocessing
from .run import require,t,digest,HERE

PANELS=("main","stresses","forward","continuous","back")
NAMES=("code","joint","merged")
FOLDER=HERE/"unified"
def grid(label,start):
    if label in ("main","stresses","forward"):
        return list(t.cases(label,start,128))
    if label=="continuous":
        return [(s,task,k,"base") for s in range(start+4000,start+4032)
                for task in ("stickL","stickR","long16","long20") for k in ("wood","mat")]
    if label=="back":
        return list(host.schedule(start+5000,32))+[
            ("reverse",s,f"{v}_{d}",k,"base") for s in range(start+7000,start+7032)
            for v in (21,30,34) for d in (145,175,230) for k in ("wood","mat")]
    raise ValueError(label)

def source(name):
    return compose() if name=="merged" else r.build(name)

def manifest(start):
    files=[Path(__file__),HERE/"join.py",HERE/"run.py",Path(t.__file__),Path(host.__file__),
           Path(audit.__file__),Path(host.reverse.__file__),Path(t.panel.__file__),Path(t.bench.__file__),
           HERE.parents[1]/"rr"/"switch.py",HERE/"UNIFIED.md"]
    return dict(start=start,baseline=t.verify()[1]["sha256"],
                drivers={str(p.relative_to(t.ROOT)):digest(p.read_bytes()) for p in files},
                sources={n:[digest(s.encode()),k] for n in NAMES[1:] for s,k in [source(n)]},
                grids={l:digest(t.encode(grid(l,start))) for l in PANELS})

def init(panel):
    global labs
    if panel=="back":
        labs=[host.Harness(*source(n)) for n in NAMES[1:]]
    else:
        t.initialize(None,{"code":None},None,panel!="main")
        r.programs={"code":(None,None)}
        for n in NAMES[1:]:
            src,k=source(n)
            t.install(t.sim,src)
            r.programs[n]=t.sim.ctrl,k

def back(case):
    rows=[]
    switching=isinstance(case[2],str) and "_" in case[2]
    with (patch.object(host.reverse,"command",command) if switching else nullcontext()):
        for i in range(3):
            actor="code" if not i else "candidate"
            lab=labs[max(i-1,0)]
            a,_=lab.run(case,actor)
            audit.check_row(case,actor,a)
            if case[0]!="rise":
                a["reverse_ticks"]=int(lab.back.sim.state[3734])
            rows.append(a)
    return rows

def freeze():
    record=manifest(9860000)
    record["parent"]=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip()
    FOLDER.mkdir(exist_ok=False)
    t.put(FOLDER/"lock.json",record)
    (FOLDER/"merged.c").write_bytes(compose()[0].encode())

def run(panel,workers,smoke=False):
    if smoke:
        start=9660000
        cases=[("reverse",start,i,k,"base") for i in (21,30,34,"return","21_175") for k in ("mat","wood")]
        cases+=list(host.schedule(start+1,2,"smoke"))
        path=HERE/"sanity"
    else:
        lock=json.loads((FOLDER/"lock.json").read_bytes())
        lock.pop("parent")
        start=lock["start"]
        require(lock==manifest(start) and (FOLDER/"merged.c").read_bytes()==compose()[0].encode(),"frozen inputs")
        cases=grid(panel,start)
        path=FOLDER/panel
    for n in NAMES[1:]:
        src,k=source(n)
        if panel=="back":host.Harness(src,k)
        else:t.compile_text("v2ctrl",src)
    path.mkdir(exist_ok=False)
    d=dict(stage="smoke" if smoke else "unified",start=time.time(),panel=panel,
           variants={"code":None,**{n:source(n)[1] for n in NAMES[1:]}},reference=False,
           cases=cases,workers=workers,version=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip())
    t.put(path/"design.json",d)
    h=hashlib.sha256()
    totals=Counter()
    with gzip.GzipFile(str(path/"stats.jsonl.gz"),"xb",compresslevel=4,mtime=0) as f:
        with ProcessPoolExecutor(max_workers=workers,mp_context=multiprocessing.get_context("spawn"),
                initializer=init,initargs=(panel,)) as pool:
            for i,rows in enumerate(pool.map(back if panel=="back" else r.work,cases),1):
                require(len(rows)==3,"missing actor")
                for n,a in zip(NAMES,rows):
                    a["actor"]=n
                    raw=t.encode(a)+b"\n"
                    f.write(raw)
                    h.update(raw)
                    totals.update({n+"/n":1,n+"/pass":int(a["success"]),n+"/fall":int(a["fall"])})
                if i%256==0 or i==len(cases):print(panel,i,len(cases),round(time.time()-d["start"]),flush=True)
    t.put(path/"complete.json",dict(totals=totals,sha256=h.hexdigest(),elapsed_s=time.time()-d["start"],
          design_sha256=digest((path/"design.json").read_bytes())))

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("stage",choices=["freeze","smoke",*PANELS])
    p.add_argument("--workers",type=int,default=10)
    a=p.parse_args()
    if a.stage=="freeze":freeze()
    elif a.stage=="smoke":run("back",2,True)
    else:run(a.stage,a.workers)
