"""One supplemental P37 controller against the already complete F15 development grid."""
from .repaired import build
from .competition import grid
from v2 import trial as t, check
from v2.check import require,digest
from .audit import metrics,encode
from collections import Counter,defaultdict
from concurrent.futures import ProcessPoolExecutor
import argparse,gzip,hashlib,json,multiprocessing as mp,subprocess,time
from pathlib import Path

DEST=Path(__file__).resolve().parent/"confirm37"
REF=DEST.parents[1]/"evidence/F15"


def init():
    src,k=build("P37")
    t.initialize(src,{"P37":k},None,False)


def run(workers):
    d=json.loads((REF/"design.json").read_bytes())
    jobs,_=grid("second")
    require(d["stage"]=="development" and list(map(list,jobs))==d["cases"] and len(jobs)==8960,"grid")
    src,k=build("P37")
    t.compile_text("v2ctrl",src)
    DEST.mkdir(exist_ok=False)
    m=dict(stage="development_P37_only",actors=["P37"],source=digest(src.encode()),knobs=k,
           start=time.time(),workers=workers,origin="F15",driver=digest(Path(__file__).read_bytes()),
           version=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
           baseline=digest((REF/"complete.json").read_bytes()))
    t.put(DEST/"design.json",m)
    h=hashlib.sha256()
    with gzip.GzipFile(str(DEST/"stats.jsonl.gz"),"xb",compresslevel=4,mtime=0) as out:
        with ProcessPoolExecutor(max_workers=workers,mp_context=mp.get_context("spawn"),initializer=init) as pool:
            for i,rows in enumerate(pool.map(t.work,jobs,chunksize=3),1):
                r,=rows
                b=t.encode(r)+b"\n"
                h.update(b)
                out.write(b)
                if i%512==0:print(i,len(jobs),round(time.time()-m["start"]),flush=True)
    t.put(DEST/"complete.json",dict(episodes=i,sha256=h.hexdigest(),elapsed_s=time.time()-m["start"],
              design_sha256=digest((DEST/"design.json").read_bytes())))


def verify():
    meta=json.loads((DEST/"design.json").read_bytes())
    e=json.loads((DEST/"complete.json").read_bytes())
    src,k=build("P37")
    require(meta["source"]==digest(src.encode()) and meta["knobs"]==k and
            meta["driver"]==digest(Path(__file__).read_bytes()) and
            digest((DEST/"design.json").read_bytes())==e["design_sha256"] and
            digest((REF/"complete.json").read_bytes())==meta["baseline"],"identity")
    d,ref,_=check.read(REF)
    require(list(ref)==grid("second")[0] and len(ref)==e["episodes"]==8960,"grid")
    counts=defaultdict(Counter)
    exceptions=[]
    h=hashlib.sha256()
    with gzip.open(DEST/"stats.jsonl.gz","rb") as f:
        for key,g in ref.items():
            line=f.readline()
            h.update(line)
            b=json.loads(line,object_pairs_hook=check.gate.unique)
            a=g["code"]
            parent=g["G37"]
            require(tuple(b[k] for k in check.KEY)==key and b["actor"]=="P37","order")
            check.gate.validate(b,key)
            require(all(a[f]==b[f] for f in check.gate.CONDITIONS+("voltage","vel_lag","drop_coeff")),"conditions")
            for choice in (a,parent):
                if b["trajectory"]==choice["trajectory"]:
                    require(all(b[f]==choice[f] for f in check.gate.SCORED),"score mismatch")
            c=metrics(a,b)
            c.update(parent_fall=int(parent["fall"]),parent_only=int(parent["fall"] and not b["fall"]),
                     child_only=int(b["fall"] and not parent["fall"]),parent_pass=int(parent["success"]))
            for group in ("all",a["kind"],a["task"],"F"+str(a["family"])):
                counts[group].update(c)
            if c["blocked"] or c["new_slide_flag"] or c["lost"]:
                exceptions.append(dict(seed=a["seed"],task=a["task"],kind=a["kind"],
                    new_fall=c["new_fall"],blocked=c["blocked"],lost=c["lost"],flags="|".join(sorted(check.flags(b)-check.flags(a))),
                    errors="|".join(b["errors"]),slip=b["slip_mm"],first=b["first_trigger"]))
        require(not f.read(1) and h.hexdigest()==e["sha256"],"incomplete")
    keys=sorted(set().union(*counts.values()))
    print(counts["all"])
    return {"groups.csv":encode([dict(group=g,**{k:int(c[k]) for k in keys}) for g,c in counts.items()]),
            "risks.csv":encode(exceptions)}


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--workers",type=int,default=3)
    p.add_argument("--run",action="store_true")
    args=p.parse_args()
    if args.run:run(args.workers)
    for path,data in verify().items():
        if args.run:
            with (DEST/path).open("xb") as stream:stream.write(data)
        else:require((DEST/path).read_bytes()==data,"mismatch "+path)
