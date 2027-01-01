"""Paired machine-level sensitivity on A78 only. No score changes.
Compute variation when leaving out each virtual machine in turn. This is a
deterministic dependence check, not an estimated physical risk interval.
"""
from .runner import *

def cluster(q,d):
    g=defaultdict(Counter)
    for c,y in d.items():
        x=q[c]
        s=g[c[0]]
        s["cases"]+=1
        s["before_fall"]+=int(x["fall"])
        s["before_pass"]+=int(x["success"])
        s["fall_reduction"]+=int(x["fall"])-int(y["fall"])
        s["pass_gain"]+=int(y["success"])-int(x["success"])
        s["hard"]+=int(bool(set(y["hard"])-set(x["hard"])))
        s["active"]+=int(y["trigger"]>0)
    total=Counter()
    for v in g.values():total.update(v)
    remain=[{k:total[k]-v[k] for k in total} for v in g.values()]
    def bounds(measure):
        y=[measure(v) for v in remain if measure(v) is not None]
        return [min(y),max(y)] if y else []
    return dict(n_machines=len(g),counts=total,
        machines_activated=sum(v["active"]>0 for v in g.values()),
        machines_with_new_hard=sum(v["hard"]>0 for v in g.values()),
        machines_with_net_fewer_falls=sum(v["fall_reduction"]>0 for v in g.values()),
        machines_with_net_more_falls=sum(v["fall_reduction"]<0 for v in g.values()),
        leave_one_out_fall_reduction=bounds(lambda v:v["fall_reduction"]),
        leave_one_out_pass_gain=bounds(lambda v:v["pass_gain"]),
        leave_one_out_relative_fall_reduction=bounds(lambda v:v["fall_reduction"]/v["before_fall"] if v["before_fall"] else None))

def review(name):
    assert name=="a78"
    h=json.loads((OUT/name/"complete.json").read_text())
    assert seal(OUT/name)==h["hash"]
    d=data(name);q=d["code"];b=d["a76b-r00"]
    assert set(q)==set(b)
    report={"batch":name,"hash":h["hash"]}
    for group,pred in (
        ("all",lambda k:True),
        ("standard",lambda k:k[3]=="base" and k[1].startswith(("short","turn"))),
        ("mat_standard",lambda k:k[2]=="mat" and k[3]=="base" and k[1].startswith(("short","turn"))),
        ("wood",lambda k:k[2]=="wood"),
        ("low_speed",lambda k:k[1] in ("short14","short20")),
        ("mat_low_speed",lambda k:k[1] in ("short14","short20") and k[2]=="mat"),
    ):
        report[group]=cluster(q,{c:y for c,y in b.items() if pred(c)})
    path=Path(__file__).parent/"evidence"/(name+"_sensitivity.json")
    if path.exists():assert json.loads(path.read_text())==report
    else:
        with path.open("x") as f:json.dump(report,f,indent=1)
    print(report["all"])
    print(report["mat_standard"])

if __name__=="__main__":review("a78")

