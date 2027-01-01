"""Aggregate the paired time-step diagnostic without rerunning an episode."""
from collections import defaultdict
import csv
import json
from pathlib import Path
from statistics import median

def run():
    root=Path("runs/resolutionFinal")
    assert (root/"summary.json").is_file()
    cells=defaultdict(dict)
    with (root/"stats.jsonl").open("rb") as f:
        for r in map(json.loads,f):
            key=r["task"],r["vx"],r["mode"],r["policy"]
            t=cells[key]
            assert r["seed"] not in t
            t[r["seed"]]=r
    assert len(cells)==36
    out=[]
    for (task,v,mode,policy),t in cells.items():
        ref=cells[task,v,"ref",policy]
        assert set(t)==set(range(707000,707128))
        for seed,r in t.items():
            b=ref[seed]
            assert r["pair"]==cells[task,v,mode,"code"][seed]["pair"]
            assert all(r[k]==b[k] for k in ("imu","voltage","mass","ground","compliance"))
            if mode=="half":
                assert r["lag_ms"]==b["lag_ms"]
        rows=list(t.values())
        x=dict(task=task,vx=v,mode=mode,policy=policy,n=len(t),
            passed=sum(r["success"] for r in rows),
            wins=sum(r["success"] and not ref[i]["success"] for i,r in t.items()),
            losses=sum(not r["success"] and ref[i]["success"] for i,r in t.items()),
            hard=sum(bool(r["hard"]) for r in rows))
        for name in ("fall","slide","limit","lateral","heading","p95","recovery","distance"):
            x[name]=sum(name in r["hard"]+r["errors"] for r in rows)
        for metric in ("slip","tilt","peak_lateral","final_y","yaw95","stop95","base_net","jitter","rms_demand"):
            obs=[r[metric] for r in rows if r.get(metric)!=None]
            x[metric]=round(median(obs),7) if obs else ""
        for i,label in [(0,"first"),(-1,"last")]:
            win=[r["windows"][i] for r in rows if task=="stand" and r["ticks"]==30000]
            x[label+"_path_mm"]=round(median(max(w["path_mm"]) for w in win),3) if win else ""
            x[label+"_net_mm"]=round(median(w["net_mm"] for w in win),3) if win else ""
        out.append(x)
    with Path("experiment01/evidence/resolution.csv").open("x",encoding="utf-8",newline="") as f:
        w=csv.DictWriter(f,list(out[0]),lineterminator="\n")
        w.writeheader()
        w.writerows(out)
    print(len(out))


if __name__=="__main__":
    run()
