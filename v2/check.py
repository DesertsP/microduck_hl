"""Fail closed on broken evidence. Keep new failures by type in each pair.
Usage: python -m v2.check runs/v2/BATCH [--out FILE] [--parity]
Exit 0: complete and all tested gates held; 1: rejected; 2: incomplete.
"""
from collections import Counter, defaultdict
from pathlib import Path
import argparse
import gzip
import hashlib
import json
import re
import numpy as np
from terrain import gate

KEY=gate.KEY
require=gate.require

def digest(data):
    return hashlib.sha256(data).hexdigest()

def read(root):
    root=Path(root)
    raw=(root/"design.json").read_bytes()
    d=json.loads(raw,object_pairs_hook=gate.unique)
    end=json.loads((root/"complete.json").read_bytes(),object_pairs_hook=gate.unique)
    if "design_sha256" in end:
        require(end["design_sha256"]==digest(raw),"design mismatch")
    if d.get("controller"):
        require(digest((root/"source.c").read_bytes())==d["controller"],"source mismatch")
    names=set(d["variants"])
    require("code" in names and d["variants"]["code"] is None,"q09")
    require((names & {"export","execution"})==({"export","execution"} if d["reference"] else set()),"profiles")
    cases={tuple(c):{} for c in d["cases"]}
    require(len(cases)==len(d["cases"])>0,"duplicated/empty design")
    total=Counter()
    stream=hashlib.sha256()
    files=[x for x in [root/"stats.jsonl",root/"stats.jsonl.gz"] if x.is_file()]
    require(len(files)==1,"missing or conflicting records")
    with (gzip.open if files[0].suffix==".gz" else open)(files[0],"rb") as f:
        for b in f:
            stream.update(b)
            r=json.loads(b,object_pairs_hook=gate.unique)
            key=tuple(r[k] for k in KEY)
            name=r["actor"]
            require(key in cases and name in names and name not in cases[key],"unknown or duplicate")
            gate.validate(r,key)
            require(r["ticks"]>0 and ("invalid" in r["hard"])==r["refused"],"invalid flag")
            cases[key][name]=r
            total.update({name+"/n":1,name+"/pass":int(r["success"]),name+"/fall":int(r["fall"])})
    require(stream.hexdigest()==end["sha256"],"stats digest")
    require(dict(total)==end["totals"],"tally")
    fields=gate.CONDITIONS+("voltage","vel_lag","drop_coeff","total_mass","weak")
    for key,g in cases.items():
        require(set(g)==names,f"incomplete {key}")
        b=g["code"]
        for r in g.values():
            require(all(r.get(k)==b.get(k) for k in fields),f"conditions {key}")
            if r["trajectory"]==b["trajectory"]:
                require(all(r[k]==b[k] for k in gate.SCORED),f"equal trace with different grade {key}")
    return d,cases,end

def flags(r):
    h=set(r["hard"])
    if r["refused"]:
        h.add("refused")
    # An expected stop at a physical fall is recorded only as the physical event.
    if "truncated" in r["errors"] and not h:
        h.add("unexplained_truncation")
    return h

def pair(a,b):
    same=a["trajectory"]==b["trajectory"]
    fresh=sorted(flags(b)-flags(a))
    violation=bool(a["kind"]=="wood" and a["success"] and not same)
    return dict(n=1,base_pass=int(a["success"]),passed=int(b["success"]),
                base_fall=int(a["fall"]),fall=int(b["fall"]),
                base_hard=int(bool(a["hard"])),hard=int(bool(b["hard"])),
                rescued=int(a["fall"] and not b["fall"]),full_rescue=int(a["fall"] and b["success"]),
                new_fall=int(b["fall"] and not a["fall"]),new_hard=int(bool(fresh)),
                changed=int(not same),lost=int(a["success"] and not b["success"]),
                gained=int(b["success"] and not a["success"]),protected=int(violation),
                active=int(b["trigger"]>0),on_success=int(b["trigger"]>0 and a["success"]),
                base_cross=int(a.get("cross_complete",False)),cross=int(b.get("cross_complete",False)),
                new_jump=int(b["jump"]>.3900002 and b["jump"]>a["jump"]+1e-7),
                **{"new_"+f+"_flag":1 for f in fresh})

def audit(groups,actor,parity=False):
    allrows=Counter()
    bykind=defaultdict(Counter)
    byfam=defaultdict(Counter)
    errors=[]
    for key,g in groups.items():
        a,b=g["code"],g[actor]
        counts=pair(a,b)
        allrows.update(counts)
        bykind[a["kind"]].update(counts)
        byfam[a["family"]].update(counts)
        if counts["new_hard"] or counts["protected"] or counts["new_jump"] or counts["lost"] or (parity and counts["changed"]):
            errors.append(dict(case=key,new_flags=sorted(flags(b)-flags(a)),lost=counts["lost"],
                               protected=counts["protected"],jump=counts["new_jump"],base_hard=a["hard"],new_hard=b["hard"],
                               first=b["first_trigger"],new_errors=sorted(set(b["errors"])-set(a["errors"]))))
    regress=[kind for kind,c in bykind.items() if c["passed"]<c["base_pass"]]
    cross=[kind for kind,c in bykind.items() if c["cross"]<c["base_cross"]]
    c=bykind.get("mat",{})
    ratio=1-c["fall"]/c["base_fall"] if c.get("base_fall") else None
    clean=not(regress or cross or allrows["new_hard"] or allrows["protected"] or allrows["new_jump"] or
              allrows["new_fall"] or (parity and allrows["changed"]))
    return dict(actor=actor,counts=allrows,by_kind=bykind,by_family=byfam,errors=errors,
                regress=regress,cross_regress=cross,mat_reduction=ratio,protected_gates=clean)

def main():
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("--parity",action="store_true")
    p.add_argument("--out",type=Path)
    a=p.parse_args()
    d,g,end=read(a.root)
    report=[audit(g,v,a.parity) for v,k in d["variants"].items() if k is not None]
    require(report,"No comparison policy")
    if a.out:
        with a.out.open("x",encoding="utf8") as f:
            json.dump(report,f,indent=1,allow_nan=False)
    for r in report:
        s=r["counts"]
        print(r["actor"],"OK" if r["protected_gates"] else "VETO",s["n"],
              "pass",s["passed"],"fall",s["fall"],"saved/full",s["rescued"],s["full_rescue"],
              "new fall/hard",s["new_fall"],s["new_hard"],"wood broken",s["protected"],
              "changed",s["changed"],"mat reduction",r["mat_reduction"],"regression",r["regress"],r["cross_regress"])
    return 0 if all(x["protected_gates"] for x in report) else 1

if __name__=="__main__":
    try:
        raise SystemExit(main())
    except (OSError,KeyError,ValueError,TypeError,EOFError) as exc:
        print("Evidence incomplete:",exc)
        raise SystemExit(2)
