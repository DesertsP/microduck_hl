"""Recalculate matched counts from the archived cases, standard library only."""
import json,sys
from pathlib import Path
from hashlib import sha256
from collections import defaultdict

D=Path(__file__).resolve().parent
manifest=json.loads((D/"manifest.json").read_bytes())
prefix="zig_" if "--zig" in sys.argv else ""
results=D/(prefix+"results.json")
cases=json.loads(results.read_bytes())
actors=manifest["actors"]
for file,digest in manifest["files"].items():
    if sha256((D.parent/file).read_bytes()).hexdigest()!=digest:
        raise ValueError(file)
jobs=[r["job"] for r in cases]
if len({tuple(x) for x in jobs})!=len(jobs) or sha256(json.dumps(jobs).encode()).hexdigest()!=manifest["jobs_hash"]:
    raise ValueError("expected ordered paired grid")
groups=defaultdict(list)
for r in cases:
    name,hz,*_=r["job"]
    groups[f"{name}-{hz}"].append(r)
    group={"rise":"strong","denied":"permission","revoke":"permission"}.get(name,"ordinary")
    groups[group].append(r)
    if name=="steady" and hz<=25:groups["slow"].append(r)
    if name in ("owner","loss","stop"):groups["resume"].append(r)

def metrics(rows,a):
    v=[r["rows"][a] for r in rows]
    m=[r["rows"]["manual"] for r in rows]
    return dict(n=len(v),falls=sum(x["fall"]>=0 for x in v),
        raw=sum(x["raw"]>=0 for x in v),passed=sum(x["pass_case"] for x in v),
        hard=sum(x["hard"]>=0 or x["fault"]>=0 for x in v),
        rejected=sum(x["refused"]>0 for x in v),limit=sum(x["clip"]>0 for x in v),
        clips=sum(x["clip"] for x in v),missed=sum(x["missed"] for x in v),
        extra=sum(x["extra"] for x in v),service=sum(bool(x["service"]) for x in v),
        same=sum(x["trajectory"]==y["trajectory"] for x,y in zip(v,m)),
        new_falls=sum(x["fall"]<0<=y["fall"] for x,y in zip(v,m)),
        saved=sum(y["fall"]<0<=x["fall"] for x,y in zip(v,m)),
        lost=sum(x["pass_case"] and not y["pass_case"] for x,y in zip(v,m)),
        gained=sum(y["pass_case"] and not x["pass_case"] for x,y in zip(v,m)))

summary={k:{a:metrics(rows,a) for a in actors} for k,rows in groups.items()}
for k,table in summary.items():
    print(k,*(str(tuple(row[f] for f in ("falls","passed","hard","rejected","limit","service","new_falls","lost"))) for row in table.values()))
diffs=[]
for r in cases:
    m=r["rows"]["manual"]
    for a in actors[:-1]:
        x=r["rows"][a]
        if (x["fall"]<0<=m["fall"]) or (x["pass_case"] and not m["pass_case"]):
            diffs.append(dict(job=r["job"],baseline=a,added_fall=x["fall"]<0<=m["fall"],
                              lost=x["pass_case"] and not m["pass_case"]))
out=dict(results_sha256=sha256(results.read_bytes()).hexdigest(),groups=summary,regressions=diffs)
(D/(prefix+"summary.json")).write_text(json.dumps(out,indent=1)+"\n")
