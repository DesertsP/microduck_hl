"""Verify the extended development run, export scores and contrast timing within machine."""
import argparse
from collections import Counter, defaultdict
import csv
import gzip
import hashlib
import io
import json
from pathlib import Path
from shutil import copyfile, copyfileobj

import numpy as np
from v2 import check
from v2.check import require, digest
from v2.reversal import candidate, diagnose
from v2.slip.scenario.review import band
from . import run as study

HERE = study.HERE
FILES = ("design.json", "complete.json")
RAW = ("stats.jsonl", "post.bin")


def seal(smoke):
    source = study.trial.OUT/("interaction_probe" if smoke else "interaction128")
    out = HERE/("probe" if smoke else "evidence")
    require((source/"complete.json").is_file(), "incomplete run")
    out.mkdir(exist_ok=False)
    for f in FILES:
        copyfile(source/f, out/f)
    for f in RAW:
        with (source/f).open("rb") as old, gzip.GzipFile(str(out/(f+".gz")), "xb", compresslevel=4, mtime=0) as new:
            copyfileobj(old, new)
    return out


def verify(path, smoke):
    meta = (path/"design.json").read_bytes()
    d = json.loads(meta)
    e = json.loads((path/"complete.json").read_bytes())
    f, _ = study.identity()
    require(digest(meta) == e["design_sha256"] and d["source"] == f["source"] and
            d["knobs"] == f["knobs"] and d["smoke"] == smoke and
            d["stage"] == "postfreeze_development_only" and
            d["script"] == digest(Path(study.__file__).read_bytes()), "identity")
    require(d["jobs"] == list(map(list, study.groups(smoke))) and
            [(n, tuple(x)) for n, x in d["matrix"]] == list(study.MATRIX.items()), "sample matrix")
    groups = {}
    h1, h2 = hashlib.sha256(), hashlib.sha256()
    with gzip.open(path/"stats.jsonl.gz","rb") as stream, gzip.open(path/"post.bin.gz","rb") as series:
        for seed, kind, task in d["jobs"]:
            prefixes = {}
            fixed = set()
            for name, config in study.MATRIX.items():
                key = (seed,kind,task,name)
                pair = {}
                for actor in ("code","S29H"):
                    raw = stream.readline()
                    h1.update(raw)
                    r = candidate.load(raw)
                    k = (seed,kind,task,*config)
                    check.require(tuple(r[s] for s in study.run.FIELDS)==k and r["actor"]==actor and
                                  r["profile"]==name, "wrong order")
                    study.candidate.gate.validate(r,key)
                    fixed.add((r["config_sha256"],tuple(r["surface"])))
                    if r["hold"]:
                        require(prefixes[(actor,k[:-1])]==r["prefix250"], "pre-drop mismatch")
                    else:
                        prefixes[(actor,k[:-1])] = r["prefix250"]
                    if r["kept"]:
                        m = max(r["ticks"]-249,0)
                        block = series.read(m*len(d["columns"])*8)
                        h2.update(block)
                        require(digest(block)==r["post_hash"], "post window")
                        traces = np.frombuffer(block,dtype="<f8").reshape(m,-1) if m else np.empty((0,len(d["columns"])))
                        diag = diagnose.detail(r,dict(zip(d["columns"],traces.T,strict=True)))
                        require(all(bool(diag[k])==r[k] for k in ("sensor_reverse","late10_fall","steady")), "timing")
                    pair[actor] = r
                a,b = pair.values()
                require(all(a[s]==b[s] for s in candidate.CONDITIONS), "unpaired")
                same = a["trajectory"]==b["trajectory"]
                require(a["kept"] == b["kept"] == (not same or seed%32==0), "window selection")
                if same:
                    require(a["post_hash"]==b["post_hash"] and
                            all(a[k]==b[k] for k in study.candidate.gate.SCORED), "different grade")
                groups[key]=pair
            require(len(fixed)==1, "different simulation setup")
        require(not stream.read(1) and not series.read(1), "trailing bytes")
    require(h1.hexdigest()==e["stats_sha256"] and h2.hexdigest()==e["post_sha256"] and
            2*len(groups)==e["episodes"], "record digest")
    return groups


def render(groups):
    by=defaultdict(Counter)
    bad=[]
    for key,pair in groups.items():
        seed,kind,task,profile=key
        a,b=pair.values()
        c=Counter(check.pair(a,b))
        extra=sorted(check.flags(b)-check.flags(a)-{"slide"})
        c["new_non_slide"]=len(extra)>0
        c["wood_pass"]=int(a["success"] and kind=="wood")
        for tag,r in (("base",a),("candidate",b)):
            c[tag+"_late10fall"]=r["late10_fall"]
            c[tag+"_reversefall"]=r["fall"] and r["sensor_reverse"]
            c[tag+"_postfall"]=r["fall"] and r["ticks"]>250
            c[tag+"_clamp"]=r["clamped"]
            c[tag+"_substeps"]=r["substeps"]
            c[tag+"_slip_"+str(band(r["slip_mm"]))]=1
            c[tag+"_steady"]=int(r["steady"])
        c["late_saved"]=a["late10_fall"] and not b["fall"]
        c["late_same"]=a["late10_fall"] and not c["changed"]
        for level,label in (("all","all"),("surface",kind),("family",a["family"]),
                            ("profile",profile),("speed",task),("speed_profile",task+"/"+profile),
                            ("surface_speed",kind+"/"+task),("detail",kind+"/"+task+"/"+profile)):
            by[(level,label)].update(c)
        if c["new_hard"] or c["lost"] or c["protected"] or c["new_jump"] or (c["base_cross"]>c["cross"]):
            bad.append(dict(seed=seed,kind=kind,task=task,profile=profile,base_pass=a["success"],lost=c["lost"],
                            protected=c["protected"],new_jump=c["new_jump"],new_fall=c["new_fall"],
                            fresh_flags="|".join(sorted(check.flags(b)-check.flags(a))),
                            errors="|".join(b["errors"]),old_slip=a["slip_mm"],slip=b["slip_mm"],
                            first=b["first_trigger"],old_trace=a["trajectory"],trace=b["trajectory"]))
    columns=sorted(set().union(*by.values()))
    results=[dict(level=level,group=label,**{k:int(row[k]) for k in columns}) for (level,label),row in by.items()]
    effects=[]
    contrasts=(("raw15","raw30"),("raw30","lag30"),("raw30","med30"),("lag30","med30"),
               ("lag15","lag30"),("med15","med30"),("med30","med30_drop"),("lag30","lag30_drop"),
               ("lag30","lag30_low"),("lag30","lag30_sag"),("lag30","lag30_both"),
               ("med30","med30_both"),("med30_both","med30_both_drop"))
    for task in study.COMMANDS:
        for x,y in contrasts:
            for actor in ("code","S29H"):
                subset=defaultdict(Counter)
                for (seed,floor,t,condition),g in groups.items():
                    if condition!=x or t!=task:
                        continue
                    a,b=g[actor],groups[seed,floor,t,y][actor]
                    delta=dict(n=1,start=a["fall"],end=b["fall"],new=not a["fall"] and b["fall"],
                               removed=a["fall"] and not b["fall"],pass0=a["success"],pass1=b["success"],
                               late0=a["late10_fall"],late1=b["late10_fall"])
                    for scope in ("all", floor):
                        subset[scope].update(delta)
                for scope,c in subset.items():
                    effects.append(dict(task=task,actor=actor,kind=scope,x=x,y=y,**c))
    print(dict(by["all","all"]))
    def table(rows):
        return diagnose.table(rows) if rows else b""
    return {"groups.csv":table(results),"exceptions.csv":table(bad),"contrasts.csv":table(effects)}


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--collect",action="store_true")
    p.add_argument("--smoke",action="store_true")
    options=p.parse_args()
    path=seal(options.smoke) if options.collect else HERE/("probe" if options.smoke else "evidence")
    pairs=verify(path,options.smoke)
    for name,raw in render(pairs).items():
        dst=path/name
        if options.collect:
            with dst.open("xb") as f:
                f.write(raw)
        else:
            require(dst.read_bytes()==raw,"report drift: "+name)


if __name__=="__main__":
    main()
