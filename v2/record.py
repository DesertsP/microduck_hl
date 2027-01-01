"""Create append-only V2 campaign records from completed simulator batches.
Training trace caches and fitted policy source are separate from the stats.
"""
import argparse
import csv
import datetime as dt
import gzip
import hashlib
import json
import shutil
from pathlib import Path
from .check import read, audit, KEY
from .trial import ROOT,OUT,sha,put

ARCH=ROOT/"v2/evidence"
INDEX=ROOT/"v2/EXPERIMENT_REGISTRY.csv"
def directory(name):
    return ROOT/"runs"/("terrain" if name in ("v2train","v2wide") else "v2")/name

def check_screen(path):
    d=json.loads((path/"design.json").read_bytes())
    c=json.loads((path/"complete.json").read_bytes())
    assert sha((path/"design.json").read_bytes())==c["design_sha256"]
    assert sha((path/"source.c").read_bytes())==d["controller"]
    keys={(tuple(k),a):t for k,a,t in d["jobs"]}
    assert len(keys)==len(d["jobs"])==c["n"]
    buf=hashlib.sha256()
    with (gzip.open(path/"stats.jsonl.gz","rb") if (path/"stats.jsonl.gz").exists() else (path/"stats.jsonl").open("rb")) as f:
        for line in f:
            buf.update(line)
            r=json.loads(line)
            t=keys.pop((tuple(r[k] for k in KEY),r["actor"]))
            assert r["first_trigger"]==t or (r["refused"] and r["ticks"]==t+1)
    assert not keys and c["sha256"]==buf.hexdigest()
    return d,c

def check_replay(path):
    d=json.loads((path/"design.json").read_bytes())
    c=json.loads((path/"complete.json").read_bytes())
    assert sha((path/"design.json").read_bytes())==c["design_sha256"]
    assert sha((path/"source.c").read_bytes())==d["controller"]
    keys=set()
    buf=hashlib.sha256()
    base=set()
    for bank,digest in d["banks"].items():
        folder=directory(bank) if path.parent==OUT else path.parent/bank
        result=json.loads((folder/"complete.json").read_bytes())
        assert result["sha256"]==digest
        for k in json.loads((folder/"design.json").read_bytes())["cases"]:
            assert tuple(k) not in base
            base.add(tuple(k))
    assert len(base)==d["cases"]
    with (gzip.open(path/"stats.jsonl.gz","rb") if (path/"stats.jsonl.gz").exists() else (path/"stats.jsonl").open("rb")) as f:
        for line in f:
            buf.update(line)
            r=json.loads(line)
            key=tuple(r[k] for k in KEY)
            assert key in base and r["actor"] in d["variants"]
            assert (key,r["actor"]) not in keys and -1<=r["replay_at"]<r["calls"]
            keys.add((key,r["actor"]))
    assert len(keys)==c["n"] and c["sha256"]==buf.hexdigest()
    return d,c

def describe(path):
    plan=json.loads((path/"design.json").read_bytes())
    if plan.get("stage")=="dev_interventions":
        d,e=check_screen(path)
        return d,e,e["n"],d["cases"],"screened intervention"
    if plan.get("stage")=="development_replay":
        d,e=check_replay(path)
        return d,e,e["n"],d["cases"],"causal replay"
    d,g,e=read(path)
    return d,e,len(g)*len(d["variants"]),len(g),"full"

def main():
    p=argparse.ArgumentParser()
    p.add_argument("names",nargs="*")
    p.add_argument("--check",action="store_true")
    p.add_argument("--purpose",default="")
    a=p.parse_args()
    rows=list(csv.DictReader(INDEX.open(encoding="utf8"))) if INDEX.exists() else []
    seen={r["batch"] for r in rows}
    assert len(rows)==len(seen)
    if a.check:
        for r in rows:
            path=ROOT/"v2"/r["evidence"]
            d,e,n,count,how=describe(path)
            assert r["batch"]==d["batch"] and e["sha256"]==r["sha256"] and n==int(r["new_rollouts"])
            assert count==int(r["cases"]) and how==r["type"]
            assert r["design_sha256"]==sha((path/"design.json").read_bytes())
            assert r["complete_sha256"]==sha((path/"complete.json").read_bytes())
        print("Main registry:",len(rows),"batches",sum(int(r["new_rollouts"]) for r in rows),"verified rollouts")
        return
    for name in a.names:
        if name in seen:
            raise ValueError("duplicate batch")
        src=directory(name)
        d,e,n,count,how=describe(src)
        dst=ARCH/name
        dst.mkdir(parents=True,exist_ok=False)
        for f in ("design.json","complete.json","source.c"):
            if (src/f).is_file():shutil.copyfile(src/f,dst/f)
        with gzip.GzipFile(str(dst/"stats.jsonl.gz"),"xb",compresslevel=5,mtime=0) as f:
            with (src/"stats.jsonl").open("rb") as data:shutil.copyfileobj(data,f)
        describe(dst)
        fields=dict(batch=name,stage=d.get("stage","development"),purpose=a.purpose,
            started=dt.datetime.fromtimestamp(d["start"],dt.timezone.utc).isoformat(timespec="seconds"),
            elapsed_s=round(e["elapsed_s"],3),git_at_manifest=d["version"],type=how,cases=count,
            new_rollouts=n,variants=" ".join(d["variants"]),evidence=f"evidence/{name}/",
            sha256=e["sha256"],design_sha256=sha((dst/"design.json").read_bytes()),
            complete_sha256=sha((dst/"complete.json").read_bytes()))
        with INDEX.open("a",encoding="utf8",newline="") as f:
            writer=csv.DictWriter(f,fieldnames=list(fields),lineterminator="\n")
            if not seen:writer.writeheader()
            writer.writerow(fields)
        seen.add(name)
        print(name,how,n,flush=True)

if __name__=="__main__":
    main()
