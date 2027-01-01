"""Post-evaluation identity and control status checks, never an input to selection."""
from .run import HERE,t,require,digest
from .review import csvdata
from .join import compose
import sys,json,gzip
import ctypes as ct

def replay(parent):
    folder=HERE/("original" if parent=="G37" else "unified")
    src,k=compose(parent)
    require(src.encode()==(folder/"merged.c").read_bytes(),"wrong controller")
    # Forward tests in all extended panels share the panel dynamics.
    for ext,labels in [(False,["main"]),(True,["stresses","forward","continuous"])]:
        t.initialize(src,{"merged":k},None,ext)
        for label in labels:
            p=folder/label
            with gzip.open(p/"stats.jsonl.gz") as f:
                for raw in f:
                    a=json.loads(raw)
                    b=json.loads(f.readline())
                    m=json.loads(f.readline())
                    require([a["actor"],b["actor"],m["actor"]]==["code",parent,"merged"],"dispatch")
                    require(m["trajectory"]==b["trajectory"],"parent altered")
                    flags=set(m["hard"])-set(a["hard"])
                    if not flags:continue
                    case=tuple(m[x] for x in ("seed","task","kind","stress"))
                    test,=t.work(case)
                    require(test["trajectory"]==m["trajectory"],"rerun mismatch")
                    s=t.sim.sim.state
                    require(s[3734]==0,"unexpected RR activation")
                    yield dict(panel=label,seed=m["seed"],task=m["task"],ground=m["kind"],
                             stress=m["stress"],new="|".join(sorted(flags)),q09_fall=a["fall"],fall=m["fall"],
                             rr_ticks=int(s[3734]),first=m["first_trigger"],first10=m["first10"],ticks=m["ticks"],
                             lag=m["lag"],imu=m["imu"],state=int(s[0]),reason=int(s[9]),
                             slip_mm=m["slip_mm"],hash=m["trajectory"])

if __name__=="__main__":
    parent=sys.argv[1]
    records=list(replay(parent))
    path=HERE/("original" if parent=="G37" else "unified")/"replays.csv"
    with path.open("xb") as f:f.write(csvdata(records))
    print("Reproduced",len(records),"new hard events without RR activation")
    for r in records:
        if 'invalid' in r["new"]:print(r)
