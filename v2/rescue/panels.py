"""Accounting across disjoint development machines. No population weighting."""
import csv
import gzip
import json
from collections import Counter
from pathlib import Path

from v2.check import require

HERE=Path(__file__).resolve().parent
PANELS={"main":"F25","second":"F15","stresses":"F24","forward":"F23"}


def rows(name):
    with (HERE/name).open(encoding="utf8", newline="") as stream:
        yield from csv.DictReader(stream)


def tally():
    counts={}
    for r in rows("groups.csv"):
        if r["suite"] in PANELS and r["group"]=="all":
            counts[r["actor"],r["suite"]]=r
    counts["P37","second"]=next(r for r in rows("confirm37/groups.csv") if r["group"]=="all")
    for path in ("filters/groups.csv","followup/filters/groups.csv"):
        for r in rows(path):
            if r["profile"]=="all":
                require(counts.setdefault((r["actor"],"filter"),r)==r,"filter conflict")
    seeds={}
    for name,folder in PANELS.items():
        raw=json.loads((HERE.parent/"evidence"/folder/"design.json").read_bytes())
        seeds[name]=[a[0] for a in raw["cases"]]
    with gzip.open(HERE/"followup/filters/stats.jsonl.gz","rb") as f:
        seeds["filter"]=[r["seed"] for r in map(json.loads,f) if r["actor"]=="P37"]
    pool=set()
    for name,ids in seeds.items():
        require(not pool.intersection(ids),name+" shares individuals")
        pool.update(ids)
        print(name,len(set(ids)),len(ids))
    common="n base_fall fall rescued new_fall full_rescue base_pass passed gained lost new_jump protected new_slide_flag"
    totals={}
    for actor in ("S29H","G37","P37"):
        s=Counter()
        for name,ids in seeds.items():
            r=counts[actor,name]
            x=Counter({k:int(r[k]) for k in common.split()})
            x["wood"]=int(r["wood" if name=="filter" else "wood_pass"])
            x["other"]=int(r["other" if name=="filter" else "other_veto"])
            require(x["n"]==len(ids) and x["fall"]==x["base_fall"]-x["rescued"]+x["new_fall"]
                    and x["passed"]==x["base_pass"]+x["gained"]-x["lost"],actor+" "+name)
            for k in ("n","base_fall","base_pass","wood"):
                require(totals.setdefault((name,k),x[k])==x[k],"baseline changed")
            s.update(x)
        print(actor,dict(s))
    print("Distinct development seeds",len(pool))


if __name__=="__main__":
    tally()
