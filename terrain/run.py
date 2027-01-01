"""Run paired, independent CPU processes with unique output directories."""
import os
for k in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS"):
    os.environ[k]="1"
from pathlib import Path
import argparse
import multiprocessing as mp
import json
import hashlib
import subprocess
import time
import sys
import itertools
from collections import Counter
import numpy as np
from .bench import Bench, HERE

def init(model,conf,save):
    global bench,variants,folder
    variants=conf
    folder=save
    bench=Bench(model,any(v is not None for v in variants.values()))

def job(item):
    seed,task,kind,stress=item
    records=[]
    for name,v in variants.items():
        actor="adaptive" if v is not None else name
        result=bench.run(seed,task,kind,stress,actor,v,trace=folder is not None)
        if folder is not None:
            row,y,aux=result
            np.savez_compressed(folder/f"{seed}-{task}-{kind}-{stress}-{name}.npz",y=y,aux=aux)
        else:
            row=result
        row['actor']=name
        records.append(row)
    return records

def batch(name,cases,variants,workers=8,model=None,save=False):
    cases=list(cases)
    if not cases or not variants or len(cases)!=len(set(cases)):raise ValueError("empty or duplicate cases")
    if not model and set(variants)&{"export","execution"}:raise ValueError("--model required")
    if not name.replace('-','').replace('_','').isalnum():raise ValueError(name)
    path=Path("runs/terrain")/name
    path.mkdir(parents=True,exist_ok=False)
    traces=path/"traces" if save else None
    if traces:traces.mkdir()
    start=time.time()
    manifest=dict(batch=name,version=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        source={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(HERE.iterdir()) if p.suffix in ('.py','.c','.h')},
        cases=cases,variants=variants,workers=workers,start=start,reference=bool(model),
        args=[x if not (i and sys.argv[i-1]=="--model") else "<local>" for i,x in enumerate(sys.argv[1:],1)])
    (path/"design.json").write_text(json.dumps(manifest,ensure_ascii=False,indent=1),encoding='utf8')
    tally=Counter()
    with (path/"stats.jsonl").open('x',encoding='utf8') as f:
        with mp.get_context("spawn").Pool(workers,init,(model,variants,traces)) as pool:
            for j,rows in enumerate(pool.imap(job,cases,chunksize=2)):
                for row in rows:
                    tally.update({row["actor"]+"/n":1,row["actor"]+"/pass":int(row['success']),row["actor"]+"/fall":int(row['fall'])})
                    f.write(json.dumps(row,separators=(',',':'),allow_nan=False)+"\n")
                if j%16==0:f.flush()
    end=dict(elapsed_s=time.time()-start,totals=tally,sha256=hashlib.sha256((path/"stats.jsonl").read_bytes()).hexdigest())
    (path/"complete.json").write_text(json.dumps(end,indent=2))
    print(end,flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("name")
    p.add_argument("--start",type=int,default=9600000)
    p.add_argument("--count",type=int,default=8)
    p.add_argument("--tasks",nargs="+", default=["short14","short20","short30","turnL","turnR"])
    p.add_argument("--kinds",nargs="+",default=["wood","mat","enter","exit","split","splitR","patch"])
    p.add_argument("--stress",nargs="+",default=["base"])
    p.add_argument("--save",action="store_true")
    p.add_argument("--workers",type=int,default=8)
    p.add_argument("--model")
    p.add_argument("--variants",type=Path)
    opt=p.parse_args()
    variants=json.loads(opt.variants.read_text()) if opt.variants else dict(code=None)
    if opt.model:variants.update(export=None,execution=None)
    batch(opt.name,itertools.product(range(opt.start,opt.start+opt.count),opt.tasks,opt.kinds,opt.stress),
          variants,opt.workers,opt.model,opt.save)

