"""Independent experiment using existing physics, scoring and deployment profiles."""
import argparse, gzip, hashlib, json, multiprocessing, subprocess, time
from pathlib import Path
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from v2 import trial as t, check
from v2.rescue import repaired, competition as c
from v2.rescue.ab_history.guard import replace
from .probe import CASES
from v2.check import require,digest

HERE=Path(__file__).resolve().parent
GATES={
    "sway":"a[107]>.135*.135",
    "side":"fabs(s[168])>.05",
    "joint":"a[107]>.135*.135 && fabs(s[168])>.05",
    "margin":"a[107]>.12*.12 && fabs(s[168])>.04",
    "longmem":"a[107]>.10*.10 && fabs(s[168])>.035",
    "scaled":"a[107]*s[168]*s[168]>.007*.007",
}
OLD="a[107]>.135*.135 || (!s[590] && (fabs(turn)>.56 || fabs(s[168])>.075))"
def build(actor):
    if actor in ("G37","P37"):
        return repaired.versions([actor])[actor]
    src,k=repaired.build("P37")
    # Only withhold a new intervention during straight movement.
    gate="o[48]>.05 && !s[590] && ("+GATES[actor]+")"
    return replace(replace(src,OLD,gate),"        double turn=k[3]*(.18-4.*s[160]-.18*s[161]);\n",""),k

def init(names,ext,model):
    global programs
    t.initialize(None,{"code":None},model,ext)
    programs={}
    for name in names:
        if name in ("code","export","execution"):
            programs[name]=(None,None)
        else:
            src,k=build(name)
            t.install(t.sim,src)
            programs[name]=t.sim.ctrl,k

def work(case):
    out=[]
    for name,(dll,k) in programs.items():
        if dll is not None:
            t.sim.ctrl=dll
            t.sim.policies["adaptive"]=dll.adaptive
        t.conf={name:k}
        out.extend(t.work(case))
    return out

def grid(label):
    if label=="target":return CASES,True
    if label=="near":
        return list(dict.fromkeys(CASES+[(seed,task,kind,stress)
                    for seed,tasks in [(9658026,["stickL","stickR"]),(9658043,["long16","long20"])]
                    for task in tasks for kind in ["mat","wood","patch","enter","exit"]
                    for stress in ["base","all","zero","bus"]] )),True
    if label=="dev":return list(t.cases("main",9668000,64)),False
    if label=="drive":return list(t.cases("forward",9661000,128)),True
    if label=="holdmain":return list(t.cases("main",9850000,128)),False
    if label=="holdstress":return list(t.cases("stresses",9850000,128)),True
    if label=="holddrive":return list(t.cases("forward",9850000,128)),True
    if label=="holdmat":
        return [(i,task,kind,"base") for i in range(9854000,9854032)
            for task in ("stickL","stickR","long16","long20") for kind in ("wood","mat")],True
    raise ValueError(label)

def identity(names):
    return {name:[digest(s.encode()),k] for name in names for s,k in [build(name)]}

def run(label,actors,workers,model):
    cases,ext=grid(label)
    blind=label.startswith("hold")
    if blind:
        lock=json.loads((HERE/"lock.json").read_bytes())
        require(actors==[lock["candidate"],"G37","P37"] and identity(actors)==lock["inputs"],"not locked")
        require(lock["driver"]==digest(Path(__file__).read_bytes()),"driver")
    require(bool(model)==(label=="holdmain"),"model")
    require(len(set(cases))==len(cases) and len(set(actors))==len(actors),"duplicates")
    inputs=identity(actors)
    for name in actors:t.compile_text("v2ctrl",build(name)[0])
    variants={"code":None,**{name:k for name,(_,k) in inputs.items()}}
    if model:variants.update(export=None,execution=None)
    path=HERE/label
    path.mkdir(exist_ok=False)
    d=dict(stage="blind" if blind else "development",cases=cases,variants=variants,inputs=inputs,
           start=time.time(),workers=workers,reference=bool(model),extended=ext,
           version=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
           model=digest(Path(model).read_bytes()) if model else None,driver=digest(Path(__file__).read_bytes()))
    t.put(path/"design.json",d)
    totals=Counter()
    h=hashlib.sha256()
    with gzip.GzipFile(str(path/"stats.jsonl.gz"),"xb",mtime=0,compresslevel=4) as f:
        with ProcessPoolExecutor(max_workers=workers,mp_context=multiprocessing.get_context("spawn"),
                initializer=init,initargs=(list(variants),ext,model)) as pool:
            for i,answers in enumerate(pool.map(work,cases),1):
                for a in answers:
                    raw=t.encode(a)+b"\n"
                    f.write(raw)
                    h.update(raw)
                    n=a["actor"]
                    totals.update({n+"/n":1,n+"/pass":int(a["success"]),n+"/fall":int(a["fall"])})
                if i%128==0 or i==len(cases):print(label,i,len(cases),round(time.time()-d["start"]),flush=True)
    t.put(path/"complete.json",dict(totals=totals,sha256=h.hexdigest(),elapsed_s=time.time()-d["start"],
        design_sha256=digest((path/"design.json").read_bytes())))
    if not blind:
        _,groups,_=check.read(path)
        for actor in actors:
            counts=Counter()
            for g in groups.values():counts.update(check.pair(g["code"],g[actor]))
            print(actor,*(counts[k] for k in "base_fall fall new_fall protected passed new_slide_flag".split()))
if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("label")
    p.add_argument("actors",nargs="+")
    p.add_argument("--workers",type=int,default=12)
    p.add_argument("--model")
    a=p.parse_args()
    run(a.label,a.actors,a.workers,a.model)
