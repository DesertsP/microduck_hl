"""Nearest contrasting development episodes. Selection uses only pre-event
motion and task matching after splitting outcomes for diagnostic purposes.
A reference event is NOT a control trigger or evidence of causality.
"""
from collections import Counter
from pathlib import Path
import argparse, json, gzip
import numpy as np
from .scan import data, sliced
from .trial import OUT, ROOT, TASKS, put, encode
from .check import KEY, flags

def cases(rows, z):
    # Classify appreciable tilt episodes with a quiet ending, including those
    # missing secondary tracking criteria. Only the nominal group must pass.
    labels=[]
    for r in rows:
        x=sliced(r,z)
        end=x[-25:]
        quiet=np.max(abs(end[:,3:5]))<.075 and np.max(abs(end[:,:2]))<.7
        if r["fall"] and r["first10"] is not None:
            v="fall"
        elif quiet and not flags(r) and r["tilt"]>=8:
            v="recovered"
        elif r["tilt"]<8 and r["success"]:
            v="ordinary"
        else:
            v="ignore"
        labels.append(v)
    return np.asarray(labels)

def code(x):
    # No future sequence information in this representation.
    return np.stack((x[:,3]*24,x[:,4]*23,x[:,0],x[:,1],x[:,2]*.5,
                    (x[:,9]+x[:,18])*2,(x[:,9]-x[:,18])*2,
                    (x[:,23]+x[:,32])*.15,(x[:,10]-x[:,19])*2,
                    (x[:,37]+x[:,46]-x[:,9]-x[:,18])*2,
                    (x[:,38]+x[:,47]-x[:,10]-x[:,19])*2),axis=1)

def match(rows,z,labels):
    # Compare the same control instant across different machines and surfaces.
    # Mean over four recent 60 ms windows, including the current control frame.
    for task in TASKS:
        wanted=[i for i,r in enumerate(rows) if r["task"]==task and labels[i]=="fall"]
        cohorts={k:np.array([i for i,r in enumerate(rows) if r["task"]==task and labels[i]==k],dtype=int)
                 for k in ["ordinary","recovered"]}
        for i in wanted:
            r=rows[i]
            t=r["first10"]-12
            if t<12:continue
            def extract(ids):
                a=np.array([rows[j]["offset"] for j in ids])+t
                idx=a[:,None]+np.arange(-11,1)
                return code(z[idx.ravel()]).reshape(len(ids),4,3,-1).mean(axis=2)
            u=extract([i])
            entry={"fall":i,"at":t}
            for k,ids in cohorts.items():
                valid=[j for j in ids if rows[j]["seed"]!=r["seed"] and t<rows[j]["ticks"]]
                if not valid:continue
                e=np.mean((u-extract(valid))**2,axis=(1,2))
                j=np.argmin(e)
                entry[k]=int(valid[j])
                entry[k+"_rms"]=float(e[j]**.5)
            yield entry

def main():
    p=argparse.ArgumentParser()
    p.add_argument("dest",type=Path)
    a=p.parse_args()
    rows,z=data()
    labels=cases(rows,z)
    links=list(match(rows,z,labels))
    keys={"fall","recovered","ordinary"}
    pairs=[r for r in links if keys<=r.keys()]
    print(Counter(labels),len(pairs))
    for k in sorted(keys):
        print(k,len(set(r[k] for r in pairs)),
              np.percentile([r[k+"_rms"] for r in pairs],[25,50,75]).round(3) if k!="fall" else "-")
    put(a.dest,dict(counts=Counter(labels),episodes=len(rows),complete=len(pairs),links=[
        {k:([rows[v][j] for j in KEY] if k in keys else v) for k,v in r.items()} for r in links]))

if __name__=="__main__":
    main()
