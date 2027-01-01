"""Count recorded per-axis target violations. No replay or change of limits.
Also estimate how often the positive neck limit alone accounts for the limit flag.
"""
from collections import Counter,defaultdict
import csv
import json
from pathlib import Path
import numpy as np

NAMES = ("left_hip_yaw left_hip_roll left_hip_pitch left_knee left_ankle neck_pitch "
         "head_pitch head_yaw head_roll right_hip_yaw right_hip_roll right_hip_pitch "
         "right_knee right_ankle").split()


def main():
    f=Path("runs/official01")
    assert (f/"summary.json").is_file()
    n=Counter()
    axes=defaultdict(Counter)
    totals=defaultdict(Counter)
    with (f/"stats.jsonl").open("rb") as src:
        for line in src:
            row=json.loads(line)
            group=row["group"],row["policy"]
            n[group]+=1
            if not row["replacements"]:
                continue
            size=row["ticks"]*14
            buf=(f/"traces"/row["file"]).read_bytes()
            req=np.frombuffer(buf,"<f8",size)
            patches=np.frombuffer(buf,[("k","<u4"),("z","<f8")],offset=8*size)
            assert len(patches)==row["replacements"]
            index=patches["k"]
            delta=req[index]-patches["z"]
            valid=abs(delta)>1.e-7
            if not valid.any():
                continue
            k=index[valid]
            joint=k%14
            t=totals[group]
            t["over"]+=1
            neck=(joint==5)&(delta[valid]>0)
            if neck.any():
                t["neck_high"]+=1
            if neck.all() and np.max(req[k])<=np.deg2rad(70.)+1.e-7:
                t["neck_only"]+=1
            t["over_frames"]+=len(np.unique(k//14))
            for j in np.unique(joint):
                a=axes[group,int(j)]
                ids=k[joint==j]
                excess=delta[valid][joint==j]
                a["episodes"]+=1
                a["frames"]+=len(ids)
                a["positive"]+=int((excess>0).sum())
                a["negative"]+=int((excess<0).sum())
                a["worst_rad"]=max(a["worst_rad"],float(np.max(abs(excess))))
                breaks=np.flatnonzero(np.diff(ids)!=14)+1
                a["streak"]=max(a["streak"],int(np.diff(np.r_[0,breaks,len(ids)]).max()))
    assert sum(n.values())==89600
    out=Path("experiment01/evidence/official01_limits.csv")
    with out.open("x",encoding="utf-8-sig",newline="") as data:
        w=csv.writer(data,lineterminator="\n")
        w.writerow("group policy n any_over unique_frames neck_high neck_only_60_to_70 index joint episodes frames positive negative worst_rad max_consecutive_frames".split())
        for g in sorted(n):
            t=totals[g]
            for j,name in enumerate(NAMES):
                a=axes[g,j]
                w.writerow([*g,n[g],t["over"],t["over_frames"],t["neck_high"],t["neck_only"],j,name,
                            a["episodes"],a["frames"],a["positive"],a["negative"],a["worst_rad"],a["streak"]])
    print(len(n),sum(n.values()),out)


if __name__=="__main__":
    main()
