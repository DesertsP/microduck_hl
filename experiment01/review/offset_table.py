"""Tabulate physical posture and field-inspired angular-rate sensitivity."""
import json, sys
from collections import defaultdict
from pathlib import Path
from statistics import median as med
from math import degrees
from .timing_report import write, p95

def load(mode):
    folder=Path("runs")/(mode+"Final")
    assert (folder/"summary.json").is_file()
    data=defaultdict(dict)
    with (folder/"stats.jsonl").open("rb") as f:
        for i,line in enumerate(f):
            r=json.loads(line)
            if i%3==0:
                tag=r["pair"]
            assert tag==r["pair"]
            bucket=data[r["policy"],r["world"]]
            assert r["seed"] not in bucket
            bucket[r["seed"]]=r
    assert i%3==2
    return data


def pose():
    rows=load("pose")
    summaries=[]
    joints=[]
    for (policy,key),t in rows.items():
        ref=rows[policy,"nominal"]
        assert set(t)==set(ref)
        x=dict(policy=policy,condition=key,n=len(t),passed=sum(r["success"] for r in t.values()),
               fall=sum("fall" in r["hard"] for r in t.values()),
               limit=sum("limit" in r["hard"] for r in t.values()),
               excess_rad=max(r["excess"] for r in t.values()),
               ended_beyond=sum(r["final_beyond_request_range"]>1e-7 for r in t.values()),
               beyond_rad=max(r["final_beyond_request_range"] for r in t.values()))
        common=[i for i,r in t.items() if r["complete"] and ref[i]["complete"]]
        x["common"]=len(common)
        r0=lambda seq:round(med(seq),6) if common else None
        x["height_delta_mm"]=r0(1000*(t[i]["stance_m"][2]-ref[i]["stance_m"][2]) for i in common)
        x["final_tilt_deg"]=r0(t[i]["final_tilt"] for i in common)
        x["max_axis_change_deg"]=r0(max(abs(degrees(t[i]["q"][j]-ref[i]["q"][j])) for j in range(14)) for i in common)
        summaries.append(x)
        for j in range(14):
            a=dict(policy=policy,condition=key,axis=j,common=len(common))
            for label in ("q","target","initial_req","initial_raw"):
                a[label+"_delta_deg"]=r0(degrees(t[i][label][j]-ref[i][label][j]) for i in common)
            joints.append(a)
    # Same biased initial measurement produces identical raw actions. A
    # physical offset changes the request in the joint frame after that.
    for (pol,key),t in rows.items():
        if key.startswith("ankleMount"):
            b=rows[pol,key.replace("Mount","Read")]
            for i,r in t.items():
                assert max(abs(u-v) for u,v in zip(r["initial_raw"],b[i]["initial_raw"]))<1.e-6
                assert max(abs(u-v-w) for u,v,w in zip(r["initial_req"],b[i]["initial_req"],r["shift"]))<1.e-6
    write(summaries,"pose.csv")
    write(joints,"pose_joints.csv")
    print(len(summaries),len(joints))


def gyro():
    rows=load("gyro")
    output=[]
    for (policy,key),t in rows.items():
        condition,bias,pace=key.split("-")
        ref=rows[policy,condition+"-zero-"+pace]
        reg=rows[policy,condition+"-"+bias+"-regular"]
        assert set(ref)==set(t)==set(reg)
        row=dict(policy=policy,condition=condition,bias=bias,pace=pace,n=len(t),
            passed=sum(r["success"] for r in t.values()),complete=sum(r["complete"] for r in t.values()),
            hard=sum(bool(r["hard"]) for r in t.values()),fall=sum("fall" in r["hard"] for r in t.values()),
            brake=sum("brake" in r["errors"] for r in t.values()),
            track=sum(any(k in r["errors"] for k in ("vx","vy","w","vx_drift","vy_drift","w_drift")) for r in t.values()),
            tilt95_deg=p95([r["tilt"] for r in t.values()]),
            stop95_mm=p95([r["worst_stop"] for r in t.values() if r["worst_stop"] is not None],1000))
        for name,base in (("zero",ref),("regular",reg)):
            row[name+"_new_fall"]=sum("fall" in r["hard"] and "fall" not in base[i]["hard"] for i,r in t.items())
            row[name+"_saved_fall"]=sum("fall" not in r["hard"] and "fall" in base[i]["hard"] for i,r in t.items())
            row[name+"_win"]=sum(r["success"] and not base[i]["success"] for i,r in t.items())
            row[name+"_loss"]=sum(not r["success"] and base[i]["success"] for i,r in t.items())
        output.append(row)
    write(output,"gyro.csv")
    print(len(output))


if __name__=="__main__":
    {"pose":pose,"gyro":gyro}[sys.argv[1]]()
