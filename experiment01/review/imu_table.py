"""Pool distinct dose points, never pool protocols or add to formal sample size."""
import csv
import json
from collections import Counter,defaultdict
from pathlib import Path
from ..inference import interval


def run():
    groups=defaultdict(Counter)
    ids=defaultdict(set)
    for batch in ["imuExposure","pitchFinal"]:
        for line in Path("runs",batch,"stats.jsonl").open("rb"):
            r=json.loads(line)
            group=(r["task"],r["world"],r["policy"])
            assert r["seed"] not in ids[group]
            ids[group].add(r["seed"])
            t=r.get("total",r["ticks"])
            start=205 if r["task"]=="entry" else 50
            stop=start+(375 if r["task"] in ("pivot","reverse") else 200)
            c=groups[group]
            c.update(dict(n=1,passed=r["success"],hard=bool(r["hard"])))
            c.update(r["hard"]+r["errors"])
            if "fall" in r["hard"]:
                c["wait" if t<=start else "moving" if t<=stop else "stop"]+=1
    with Path("experiment01/evidence/imu.csv").open("x",encoding="utf-8-sig",newline="") as f:
        writer=csv.writer(f,lineterminator="\n")
        fields="n passed hard fall wait moving stop limit entry brake steps".split()
        writer.writerow(["task","orientation","policy",*fields,"pass_lo95","pass_hi95"])
        for group,c in sorted(groups.items()):
            assert ids[group]==set(range(706000,706128))
            writer.writerow([*group,*[c[k] for k in fields],*interval(c["passed"],128)])
    print(len(groups),sum(c["n"] for c in groups.values()))


if __name__=="__main__":
    run()
