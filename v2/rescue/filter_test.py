"""Selected stress follow-up, only on the previously specified 128 development machines.

Reuse verified q09 and S29H results. Run the three alternative controllers from
the initial physical state. Condition selection is post-hoc and never formal.
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import gzip
import hashlib
from pathlib import Path
import subprocess
import time
import multiprocessing as mp

from .guarded import versions
from v2 import check, trial
from v2.check import digest, require
from v2.interaction import run as engine
from v2.reversal import candidate, diagnose, run
from terrain import bench, gate

HERE = Path(__file__).resolve().parent
ARCHIVE = HERE.parent / "interaction/evidence"
PROFILES = ("lag30", "med30", "med30_both", "med30_both_drop")
ACTORS = ("G33", "G37", "S29G")


def base():
    meta = candidate.load((ARCHIVE/"complete.json").read_bytes())
    d = candidate.load((ARCHIVE/"design.json").read_bytes())
    require(digest((ARCHIVE/"design.json").read_bytes())==meta["design_sha256"] and
            d["stage"]=="postfreeze_development_only" and not d["smoke"] and
            d["script"]==digest(Path(engine.__file__).read_bytes()), "base inputs")
    h = hashlib.sha256()
    groups = {}
    with gzip.open(ARCHIVE/"stats.jsonl.gz","rb") as stream:
        for group in engine.groups(False):
            for label, settings in engine.MATRIX.items():
                for actor in ("code","S29H"):
                    raw=stream.readline()
                    h.update(raw)
                    if label not in PROFILES:
                        continue
                    row=candidate.load(raw)
                    require(row["actor"]==actor and row["profile"]==label and
                            tuple(row[k] for k in run.FIELDS)==group+settings, "base grid")
                    groups.setdefault((*group,label),{})[actor]=row
        require(not stream.read(1) and h.hexdigest()==meta["stats_sha256"],"unverified base records")
    return groups,meta


def init():
    global engines, controls
    engines=run.engines(run.instrument())
    _,probe=engines.__enter__()
    engine.probe=probe
    engine.direct=probe.lab.run
    controls={}
    for actor,(src,k) in versions(ACTORS).items():
        probe.lab.run=engine.direct
        candidate.install(probe,src,k)
        controls[actor]=(probe.lab.ctrl,probe.lab.run)


def block(item):
    group,baseline=item
    prefixes={name:{} for name in ACTORS}
    def observe(y,mode,segments,x,aux,events):
        rec=trial.base_score(y,mode,segments,x,aux,events)
        rec.update(trial.crossing(y,aux,group[1]))
        if "ordered" in rec:
            rec["cross_complete"]=bool(rec["success"] and rec["ordered"] and rec["after_steps"] and rec["ended_across"])
        return rec
    bench.runscore=observe
    result=[]
    for label in PROFILES:
        case=group+engine.MATRIX[label]
        for name in ACTORS:
            lib,engine.adapt=controls[name]
            engine.probe.lab.ctrl=lib
            engine.probe.lab.policies["adaptive"]=lib.adaptive
            row,_=engine.rollout(case,label,name,baseline[label],prefixes[name])
            result.append(run.dumps(row))
    return b"".join(result)


def execute(workers):
    groups,meta=base()
    init()
    require(candidate.environment()["engine"]==candidate.load((ARCHIVE/"design.json").read_bytes())["engine"],"simulation drift")
    folder=HERE/"filters"
    folder.mkdir(exist_ok=False)
    args=[(group,{k:groups[group+(k,)]["code"] for k in PROFILES}) for group in engine.groups(False)]
    d=dict(stage="posthoc_development",programs={name:[digest(src.encode()),k] for name,(src,k) in versions(ACTORS).items()},
           baseline=meta["stats_sha256"],profiles=PROFILES,workers=workers,start=time.time(),
           script=digest(Path(__file__).read_bytes()),git_at_manifest=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip())
    trial.put(folder/"design.json",d)
    h=hashlib.sha256()
    with gzip.GzipFile(str(folder/"stats.jsonl.gz"), "xb",compresslevel=4,mtime=0) as f:
        with ProcessPoolExecutor(max_workers=workers,mp_context=mp.get_context("spawn"),initializer=init) as pool:
            for i,records in enumerate(pool.map(block,args),1):
                f.write(records)
                h.update(records)
                if i%128==0:
                    print(i,len(args),round(time.time()-d["start"]),flush=True)
    trial.put(folder/"complete.json",dict(episodes=len(args)*len(ACTORS)*len(PROFILES),
              sha256=h.hexdigest(),design_sha256=digest((folder/"design.json").read_bytes()),elapsed_s=time.time()-d["start"]))


def review():
    folder=HERE/"filters"
    groups,meta=base()
    d=candidate.load((folder/"design.json").read_bytes())
    e=candidate.load((folder/"complete.json").read_bytes())
    require(meta["stats_sha256"]==d["baseline"] and digest((folder/"design.json").read_bytes())==e["design_sha256"] and
            d["programs"]=={n:[digest(s.encode()),k] for n,(s,k) in versions(ACTORS).items()} and
            e["episodes"]==len(groups)*len(ACTORS) and d["script"]==digest(Path(__file__).read_bytes()),"metadata")
    h=hashlib.sha256()
    with gzip.open(folder/"stats.jsonl.gz","rb") as f:
        for key,g in groups.items():
            for actor in ACTORS:
                raw=f.readline()
                h.update(raw)
                r=candidate.load(raw)
                gate.validate(r,key)
                a=g["code"]
                require(all(r[x]==a[x] for x in candidate.CONDITIONS) and r["profile"]==key[-1] and
                        r["actor"]==actor,"unpaired")
                if r["hold"]:
                    require(r["prefix250"]==groups[(*key[:3],"med30_both")][actor]["prefix250"], "missing read")
                if r["trajectory"]==a["trajectory"]:
                    require(all(r[k]==a[k] for k in gate.SCORED) and r["post_hash"]==a["post_hash"],"inconsistent match")
                g[actor]=r
        require(not f.read(1) and h.hexdigest()==e["sha256"],"incomplete stream")
    return groups


def report(groups,write=False):
    rows=[]
    failures=[]
    for actor in ("S29H",*ACTORS):
        for label in ("all",*PROFILES):
            c=Counter()
            for key,g in groups.items():
                if label!="all" and key[3]!=label:
                    continue
                a,b=g["code"],g[actor]
                q=check.pair(a,b)
                c.update(q)
                new=check.flags(b)-check.flags(a)-{"slide"}
                c["other"]+=bool(new-{"fall"})
                c["wood"]+=bool(a["kind"]=="wood" and a["success"])
                if label=="all" and (new or q["protected"] or q["new_jump"] or (g["S29H"]["fall"] and not a["fall"])):
                    failures.append(dict(actor=actor,case="/".join(map(str,key)),new_flags="|".join(sorted(new)),
                                  new_fall=q["new_fall"],original_fall=a["fall"],S29H_fall=g["S29H"]["fall"],
                                  protected=q["protected"],jump=q["new_jump"],slip_mm=b["slip_mm"],
                                  trigger=b["first_trigger"],first10=b["first10"],ticks=b["ticks"]))
            row=dict(actor=actor,profile=label,**{k:c[k] for k in
                "n base_fall fall rescued new_fall full_rescue other new_jump new_slide_flag wood protected base_pass passed lost gained".split()})
            rows.append(row)
            if label=="all":print(row)
    for f,raw in (("groups.csv",diagnose.table(rows)),("risks.csv",diagnose.table(failures))):
        path=HERE/"filters"/f
        if write:
            with path.open("xb") as out:
                out.write(raw)
        else:
            require(path.read_bytes()==raw,"output drift")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--run",action="store_true")
    p.add_argument("--workers",type=int,default=9)
    a=p.parse_args()
    if a.run:
        execute(a.workers)
    report(review(),a.run)
