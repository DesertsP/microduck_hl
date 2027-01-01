"""Development traces as contiguous memory maps. No access to evaluation bundles."""
from pathlib import Path
from multiprocessing import get_context
import json
import numpy as np
from .trial import OUT, sha, encode, put, bench
from .check import read
import argparse

SOURCES=["v2train","v2wide"]

def collect(r):
    path=Path("runs/terrain")/r["batch"]/"traces"/"{seed}-{task}-{kind}-{stress}-code.npz".format(**r)
    with np.load(path) as f:
        y=f["y"]
    if sha(y.tobytes())!=r["trajectory"]:
        raise ValueError(path)
    # Body pose, actual contacts and material remain on the evaluation side.
    x=bench.commands(r["seed"],r["task"])[0]
    obs=np.zeros((len(y),66),dtype="<f4")
    obs[:,:34]=y[:,16:50]
    obs[1:,34:48]=y[:-1,50:64]
    obs[:,48:51]=x[:len(y),:3]
    obs[:,51:65]=y[:,50:64]  # current q09 outputs
    obs[:,65]=1
    return obs

def build(workers):
    folder=OUT/"scan"
    folder.mkdir(exist_ok=False,parents=True)
    jobs=[]
    for batch in SOURCES:
        d,groups,end=read(Path("runs/terrain")/batch)
        rows=[dict(g["code"],batch=batch) for g in groups.values()]
        if any(not 9610000<=r["seed"]<9650000 for r in rows):
            raise ValueError("nondev")
        jobs.extend(rows)
    i=0
    with (folder/"data.bin").open("xb") as f,get_context("spawn").Pool(workers) as pool:
        for r,obs in zip(jobs,pool.imap(collect,jobs,chunksize=4),strict=True):
            r["offset"]=i
            obs.tofile(f)
            i+=len(obs)
    put(folder/"design.json",{"episodes":jobs,"ticks":i})
    print(i,len(jobs))

def data():
    path=OUT/"scan"
    info=json.loads((path/"design.json").read_bytes())
    return info["episodes"],np.memmap(path/"data.bin",mode="r",dtype="<f4",shape=(info["ticks"],66))

def sliced(r,x):
    return x[r["offset"]:r["offset"]+r["ticks"]]

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--workers",type=int,default=3)
    build(p.parse_args().workers)
