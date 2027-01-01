"""Aggregate independent post-disclosure research cohorts without changing scores."""
from collections import defaultdict
import json
from pathlib import Path
from statistics import median
from .timing_report import p95,write


def main():
    out=[]
    for key in ("rescueScan","rescueDelay","rescuePanel","rescueCheck"):
        root=Path("runs")/key
        assert (root/"summary.json").is_file()
        group=defaultdict(list)
        pairs=defaultdict(dict)
        with (root/"stats.jsonl").open("rb") as f:
            for line in f:
                r=json.loads(line)
                task=r["task"]
                pol=r["policy"]
                if task=="phase":
                    name="stop"
                elif task=="cycle":
                    name="cycle-high" if r.get("forced30") or key=="rescueDelay" else "cycle"
                elif task in ("long","short"):
                    name=task+str(round(r["vx"]*100))
                else:
                    name=task
                pair=(name,r["world"],r["pair"])
                assert pol not in pairs[pair]
                pairs[pair][pol]=r
                r["_id"]=pair
                group[pol,name,"all"].append(r)
                if key=="rescueCheck":
                    for label in ["family"+str(r["family"]),"world-"+r["world"]]:
                        group[pol,name,label].append(r)
                    if name=="stop":
                        group[pol,name,"support"+str(r["phase"])].append(r)
                        group[pol,name,"cmd"+str(r["cmd"])].append(r)
                        if r["world"]=="nominal":
                            group[pol,name,"forced-"+str(r["delay"]*5)+"-"+str(r["imu"]*20)].append(r)
                    if name.startswith("omni-"):
                        group[pol,"omni","all"].append(r)
            assert len(set(map(len,pairs.values())))==1
        for (p,task,subset),rr in group.items():
            base=[pairs[r["_id"]]["code"] for r in rr]
            same=subset.startswith("support")
            item=dict(batch=key,task=task,subset=subset,actor=p,n=len(rr),
                machines=len({r["seed"] for r in rr}),passed=sum(r["success"] for r in rr),
                hard=sum(bool(r["hard"]) for r in rr),fall=sum(r["fall"] for r in rr),
                limit=sum("limit" in r["hard"] for r in rr),
                late=sum(r.get("fall_time") is not None and r["fall_time"]>=100 for r in rr),
                stable3=sum(r.get("stable3",False) for r in rr) if task=="stop" else None,
                active=sum(r["interventions"]>0 for r in rr),
                new_falls=None if same else sum(r["fall"] and not v["fall"] for r,v in zip(rr,base)),
                saved=None if same else sum(not r["fall"] and v["fall"] for r,v in zip(rr,base)))
            for e in ("start","distance","brake","both_feet","settle","p95","vx","vy","w","heading","lateral","steps","truncated"):
                item[e]=sum(e in r["errors"] for r in rr)
            for k in ("slip","stop","stop95","tilt","max_jump","peak_lateral","yaw95","dx"):
                valid=[r[k] for r in rr if r.get(k)!=None]
                item[k+"_n"]=len(valid)
                item[k+"_med"]=round(median(valid),7) if valid else None
                item[k+"_p95"]=p95(valid)
            out.append(item)
    write(out,"rescue.csv")
    print(len(out))


if __name__=="__main__":
    main()
