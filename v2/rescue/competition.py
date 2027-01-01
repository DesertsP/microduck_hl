"""Full multi-source development comparison. Run every actor from the initial state."""
from v2 import trial as t, check
from .revisit import origin, V2
from v2.check import require, digest
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import gzip
import hashlib
import json
import multiprocessing as mp
from pathlib import Path
import subprocess
import time

HERE = Path(__file__).resolve().parent
POOL = {
    "B33": ("n33", "h0.025"), "B37": ("n37", "g0.85_0.044"),
    "B38": ("n38", "z0.72_0.45"), "B42": ("n42", "B42"),
    "B31": ("n31", "d0.44"), "B36": ("n36", "w0.33_0.62"),
    "S29G": ("pre53_main", "S29G"), "B45M": ("pre31_main", "B45M"),
    "S29H": ("pre63_main", "S29H"), "R07": ("gate15","r07"),
    "L00": ("foot19b","l00"), "M14": ("motion06","m14"),
    "B41": ("n41","B41")
}


def versions(names):
    programs = {}
    for name in names:
        batch, actor = POOL[name]
        if batch.startswith("n"):
            p = V2 / "b/evidence"
            data = json.loads((p/batch/"design.json").read_bytes())
            sha = data["source"]
            raw = gzip.decompress((p/"programs"/(sha[:16]+".c.gz")).read_bytes())
            require(digest(raw)==sha and raw.startswith(t.BASE.encode()), "invalid program")
            programs[name] = raw.decode(), data["variants"][actor]
        else:
            programs[name] = origin(batch,actor)
    require(len(programs)==len(names) and programs, "duplicate or empty")
    return programs


def grid(label):
    if label=="sentinel":
        jobs=set()
        for s in ("extras",):
            design=json.loads((V2/"evidence"/("witness36_U08M_"+s)/"design.json").read_bytes())
            jobs.update(map(tuple,design["cases"]))
        jobs.add((9667043,"long16","enter","base"))
        return sorted(jobs),True
    if label=="edge":
        design=json.loads((V2/"evidence/witness36_U08M_short/design.json").read_bytes())
        jobs=set(map(tuple,design["cases"]))
        jobs.update(((9626950,"short14","splitR","base"),(9627446,"short14","mat","base"),
                     (9665665,"short20","patch","base"),(9665508,"short20","mat","base")))
        return sorted(jobs),False
    start = dict(main=9659000, second=9659200, stresses=9657100, forward=9656000)[label]
    return list(t.cases("main" if label=="second" else label,start,256 if label=="second" else 128)), label in ("stresses","forward")


def init(names,ext):
    global policies
    t.initialize(None,{"code":None},None,ext)
    policies={"code":(None, None)}
    for name,(source,values) in versions(names).items():
        t.install(t.sim,source)
        policies[name]=t.sim.ctrl,values


def work(case):
    result=[]
    for name,(dll,knobs) in policies.items():
        if dll is not None:
            t.sim.ctrl=dll
            t.sim.policies["adaptive"]=dll.adaptive
        t.conf={name:knobs}
        result.extend(t.work(case))
    return result


def assemble(label,names,workers,batch):
    cases,ext=grid(label)
    require(cases and all(9610000 <= k[0] < 9670000 for k in cases), "development only")
    require(batch.isalnum() and batch.startswith("F"),"bad batch")
    programs=versions(names)
    baseline=t.verify()[1]["sha256"]
    for src,_ in programs.values():
        t.compile_text("v2ctrl",src)
    folder=t.OUT/batch
    folder.mkdir(exist_ok=False)
    variants={"code":None,**{k:v for k,(_,v) in programs.items()}}
    d=dict(stage="development", experiment="fall_first", version=subprocess.check_output(
        ["git","rev-parse","HEAD"],text=True).strip(),workers=workers, cases=cases,
        extended=ext, controller=None, baseline=baseline, reference=False, variants=variants,
        inputs={n:[*POOL[n],digest(s.encode())] for n,(s,v) in programs.items()},
        source={p.name:digest(p.read_bytes()) for p in (Path(__file__),Path(t.__file__),
                  Path(t.bench.__file__),Path(t.panel.__file__),t.ROOT/"terrain/contact.py",
                  t.ROOT/"sim/frozen_env.py",t.ROOT/"experiment01/score.py",t.ROOT/"experiment01/revision.py")},
        batch=batch, panel=label, start=time.time(), args=["v2.rescue.competition",batch,label,*names,"--workers",workers])
    t.put(folder/"design.json",d)
    h=hashlib.sha256()
    totals=Counter()
    with (folder/"stats.jsonl").open("xb") as f:
        with ProcessPoolExecutor(max_workers=workers,mp_context=mp.get_context("spawn"),
                                 initializer=init,initargs=(names,ext)) as pool:
            for i,rows in enumerate(pool.map(work,cases),1):
                require([r["actor"] for r in rows]==list(variants),"wrong order")
                for r in rows:
                    row=t.encode(r)+b"\n"
                    f.write(row)
                    h.update(row)
                    key=r["actor"]
                    totals.update({key+"/n":1,key+"/pass":int(r["success"]),key+"/fall":int(r["fall"])})
                if i%256==0 or i==len(cases):
                    f.flush()
                    print(batch,i,len(cases),round(time.time()-d["start"]),flush=True)
    t.put(folder/"complete.json",dict(totals=totals,elapsed_s=time.time()-d["start"],
          sha256=h.hexdigest(),design_sha256=digest((folder/"design.json").read_bytes())))
    _,groups,_=check.read(folder)
    for name in names:
        a=check.audit(groups,name)
        z=a["counts"]
        print(batch,name,"saved / full / new fall / new hard / added slide / wood changed",
              *[z[k] for k in ("rescued","full_rescue","new_fall","new_hard","new_slide_flag","protected")],
              "mat reduction",a["mat_reduction"],flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("batch")
    p.add_argument("suite",choices=["main","stresses","forward","second","edge","sentinel"])
    p.add_argument("actors",nargs="+",choices=list(POOL))
    p.add_argument("--workers",type=int,default=8)
    a=p.parse_args()
    assemble(a.suite,a.actors,a.workers,a.batch)
