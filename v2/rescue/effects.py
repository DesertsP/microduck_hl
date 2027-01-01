"""Direct parent/child contrasts on matched development inputs, with no reruns."""
import argparse
from collections import Counter
import csv
from pathlib import Path

from v2.check import require
from .audit import read_batches, encode, HERE, V2

PAIRS=[("A05","GA"),("B33","G33"),("B37","G37"),("G33","P33"),("G37","P37"),
       ("P33","Q33R"),("S29H","G33"),("S29H","G37"),("S29H","P33"),("S29H","P37")]


def summary(a,b,base):
    require(all(r["seed"]==a["seed"] and r["task"]==a["task"] and r["kind"]==a["kind"] and
                r["stress"]==a["stress"] for r in (base,b)), "unpaired contrast")
    return dict(n=1,changed=a["trajectory"]!=b["trajectory"],pre=a["fall"],post=b["fall"],
        pre_only=a["fall"] and not b["fall"],post_only=not a["fall"] and b["fall"],
        more_saves=base["fall"] and a["fall"] and not b["fall"],
        fewer_saves=base["fall"] and not a["fall"] and b["fall"],
        removed_new=not base["fall"] and a["fall"] and not b["fall"],
        introduced=not base["fall"] and not a["fall"] and b["fall"],
        pass0=a["success"],pass1=b["success"],gained=not a["success"] and b["success"],
        lost=a["success"] and not b["success"],
        pre_trig=a["trigger"]>0,post_trig=b["trigger"]>0,
        pre_stop_save=base["fall"] and not a["fall"] and base["task"] in ("short14","short20","short30")
                      and (base.get("first10") or -1)>=250,
        post_stop_save=base["fall"] and not b["fall"] and base["task"] in ("short14","short20","short30")
                       and (base.get("first10") or -1)>=250)


def compare(suite,groups):
    for parent,child in PAIRS:
        if parent not in groups or child not in groups:
            continue
        xs,ys=groups[parent],groups[child]
        counts={"all":Counter(),"mat":Counter()}
        for (base,a),(check,b) in zip(xs,ys,strict=True):
            require(base["trajectory"]==check["trajectory"],"control drift")
            delta=summary(a,b,base)
            counts["all"].update(delta)
            if a["kind"]=="mat":
                counts["mat"].update(delta)
        for group,s in counts.items():
            if s:
                require(s["pre"]-s["post"]==s["more_saves"]+s["removed_new"]-
                        s["fewer_saves"]-s["introduced"],"fall accounting")
                yield dict(suite=suite,group=group,old=parent,new=child,**s)


def contrast():
    from . import filter_test as test
    from .repaired import versions
    batches=[r["batch"] for r in csv.DictReader((V2/"EXPERIMENT_REGISTRY.csv").open(encoding="utf8"))
             if r["batch"].startswith("F") and r["batch"][1:2].isdigit()]
    _,records=read_batches([V2/"evidence"/n for n in batches])
    out=[]
    for suite in ("main","second","forward","stresses","edge","sentinel"):
        rows={actor:r for (k,actor),(_,r) in records.items() if k==suite}
        out.extend(compare(suite,rows))
    del records
    first=test.review()
    # The same fixed development matrix was used twice with different actors.
    test.ACTORS=("P33","Q33R","P37")
    test.versions=versions
    test.HERE=HERE/"followup"
    second=test.review()
    require(first.keys()==second.keys(), "different filter samples")
    by_actor={}
    for key,g in first.items():
        same=second[key]
        require(all(g[k]==same[k] for k in ("code","S29H")), "filter reference")
        for name,r in (g|same).items():
            by_actor.setdefault(name,[]).append((g["code"],r))
    out.extend(compare("filter",by_actor))
    return encode(out)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--write",action="store_true")
    args=p.parse_args()
    data=contrast()
    output=HERE/"effects.csv"
    if args.write:
        with output.open("xb") as f:f.write(data)
    else:
        require(output.read_bytes()==data, "effects changed")
    print("Verified paired control changes")
