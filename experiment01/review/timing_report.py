"""Post-hoc paired phase and timing summaries. No changes to official results."""
from collections import defaultdict
import csv, json, math
from pathlib import Path


def p95(values,mul=1):
    if not values:
        return None
    a=sorted(values)
    x=.95*(len(a)-1)
    j=int(x)
    return round(mul*(a[j]+(x-j)*(a[math.ceil(x)]-a[j])),4)


def write(items,path):
    with Path("experiment01/evidence",path).open("x",encoding="utf-8",newline="") as f:
        w=csv.DictWriter(f,list(items[0]),lineterminator="\n")
        w.writeheader()
        w.writerows(items)


def roll(rows):
    falls=[r for r in rows if r["fall"]]
    stops=[r["stop"] for r in rows if r["stop"]!=None]
    return dict(n=len(rows),machines=len({r["seed"] for r in rows}),
        passed=sum(r["success"] for r in rows),hard=sum(bool(r["hard"]) for r in rows),
        fall3=len(falls),fallen_machines=len({r["seed"] for r in falls}),
        before=sum(r["fall_frame"]<0 for r in falls),
        after=sum(0<=r["fall_frame"]<100 for r in falls),
        late=sum(r["fall_frame"]>=100 for r in falls),
        late_tilt=sum(r["late_unstable"] for r in rows),
        limit=sum("limit" in r["hard"] for r in rows),
        brake=sum("brake" in r["errors"] for r in rows),
        track=sum(any(k in r["errors"] for k in ("vx","vy","w","vx_drift","vy_drift","w_drift")) for r in rows),
        stop_n=len(stops),stop95_mm=p95(stops,1000),
        tilt95_deg=p95([r["tilt"] for r in rows]),slip95_mm=p95([r["slip"] for r in rows],1000))


def phase():
    root=Path("runs/phaseFinal")
    assert (root/"summary.json").is_file()
    design=json.loads((root/"design.json").read_bytes())
    by=defaultdict(list)
    refs={}
    with (root/"stats.jsonl").open("rb") as f:
        for i,line in enumerate(f):
            r=json.loads(line)
            assert r["policy"]==design["policies"][i%3]
            if not i%3:
                pair=r["pair"]
            assert r["pair"]==pair
            p,d,m,k,z=r["policy"],r["delay"],r["imu"],r["task"],r["offset"]
            if (d,m)==(15,0):
                refs[p,k,r["seed"],z]=r
            for a,b,c,e,g,h in [(p,d,m,"*","*","*"),(p,d,m,k,"*","*"),
                       (p,d,m,"*",r["phase"],"*"),(p,d,m,"*","*",z),
                       (p,d,m,k,r["phase"],"*"),(p,d,m,k,"*",z)]:
                by[a,b,c,e,g,h].append(r)
    out=[]
    for (p,d,m,k,g,z),rows in by.items():
        row=dict(policy=p,delay_ms=d,imu_ms=m,task=k,phase=g,offset=z,**roll(rows))
        # Unlike a chosen time offset, support side can differ across delays.
        if g=="*":
            y=[refs[p,r["task"],r["seed"],r["offset"]] for r in rows]
            row.update(wins=sum(r["success"] and not a["success"] for r,a in zip(rows,y)),
                losses=sum(not r["success"] and a["success"] for r,a in zip(rows,y)),
                added_falls=sum(r["fall"] and not a["fall"] for r,a in zip(rows,y)),
                saved_falls=sum(not r["fall"] and a["fall"] for r,a in zip(rows,y)))
        out.append(row)
    write(out,"phase.csv")
    for r in out:
        if r["task"]==r["offset"]==r["phase"]=="*":
            assert r["n"]==r["machines"]*60
    print(len(out),"cells")


if __name__=="__main__":
    phase()
