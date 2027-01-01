"""R01 evidence pack and independent paired summary, run from repository root."""
from pathlib import Path
import json,gzip,hashlib,csv,sys
from collections import Counter
from statistics import median

HERE=Path(__file__).parent
OUT=Path("runs/rise")
ARCHIVE=HERE/"evidence"
BATCHES=("dev","search","early","cross","check")
def sha(data):return hashlib.sha256(data).hexdigest()

def pack(name):
    src=OUT/name
    folder=ARCHIVE/name
    data=(src/"stats.jsonl").read_bytes()
    assert sha(data)==json.loads((src/"complete.json").read_bytes())["sha256"]
    folder.mkdir(exist_ok=False,parents=True)
    for filename in ("design.json","complete.json"):
        (folder/filename).write_bytes((src/filename).read_bytes())
    (folder/"stats.jsonl.gz").write_bytes(gzip.compress(data,mtime=0))

def read(name):
    folder=ARCHIVE/name
    data=gzip.decompress((folder/"stats.jsonl.gz").read_bytes())
    end=json.loads((folder/"complete.json").read_bytes())
    design=json.loads((folder/"design.json").read_bytes())
    assert sha(data)==end["sha256"]
    rows=[json.loads(line) for line in data.splitlines()]
    totals={key:Counter() for key in design["variants"]}
    assert len(rows)==len(design["cases"])*len(totals)
    groups=[]
    for index,conf in enumerate(design["cases"]):
        group=rows[index*len(totals):(index+1)*len(totals)]
        assert len(set(r["start_hash"] for r in group))==1
        for key,r in zip(totals,group,strict=True):
            assert key==r["actor"]
            assert conf==[r[k] for k in ("seed","wait","prior","stress","kind")]
            assert r["ok"]== (not (r["hard"] or r["bad"]))
            totals[key].update(dict(n=1,ok=int(r["ok"]),fall=int("fall" in r["hard"]),refuse=int("refusal" in r["hard"])))
        groups.append(group)
    assert end["summary"]==totals
    return groups,design,end

def summary(name,groups):
    a,b=zip(*groups)
    out=dict(group=name,machines=len(set(r["seed"] for r in a)),n=len(a))
    for rows in (a,b):
        prefix=rows[0]["actor"]+"_"
        for k,v in dict(ok=sum(r["ok"] for r in rows),back=sum((r["fall_pitch"] or 0)<0 for r in rows),
            front=sum((r["fall_pitch"] or 0)>0 for r in rows),refuse=sum("refusal" in r["hard"] for r in rows),
            limit=sum("limit" in r["hard"] for r in rows),peak_jump=max(r["jump"] for r in rows),
            med_com600=median(r["com600"] for r in rows),med_x600=median(r["x600"] for r in rows)).items():
            out[prefix+k]=round(v,5)
    out["saved"]=sum(not r["ok"] and s["ok"] for r,s in groups)
    out["lost"]=sum(r["ok"] and not s["ok"] for r,s in groups)
    out["new_fall"]=sum(r["fall_tick"] is None and s["fall_tick"] is not None for r,s in groups)
    out["new_fall_seeds"]=len(set(r["seed"] for r,s in groups if r["fall_tick"] is None and s["fall_tick"] is not None))
    return out

def table(groups):
    yield summary("all",groups)
    for kind in ("wood","mat","split"):
        pairs=[p for p in groups if p[0]["kind"]==kind]
        yield summary(kind,pairs)
    for field in ["base","weak","zero","drop","combo"]:
        pairs=[p for p in groups if p[0]["kind"]=="wood" and p[0]["wait"]==109 and not p[0]["prior"] and p[0]["stress"]==field]
        yield summary("109_"+field,pairs)
    for wait in [0,77,109,250]:
        pairs=[p for p in groups if p[0]["kind"]=="wood" and p[0]["wait"]==wait and p[0]["prior"]==(wait==109)]
        yield summary(str(wait)+("_prior" if wait==109 else ""),pairs)
    for f in range(4):
        yield summary(f"wood_f{f}", [p for p in groups if p[0]["kind"]=="wood" and p[0]["seed"]%4==f])

if __name__=="__main__":
    archive="--pack" in sys.argv
    for key in BATCHES:
        if archive:pack(key)
        groups,design,end=read(key)
        print(key,design["git"][:8],len(groups),end["sha256"])
    assert design["variants"]==json.loads((HERE/"candidate.json").read_bytes())
    assert all(9805000<=g[0]["seed"]<9805096 for g in groups)
    rows=list(table(groups))
    import io
    buf=io.StringIO()
    writer=csv.DictWriter(buf,rows[0].keys(),lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    if archive:
        with (HERE/"results.csv").open("xb") as f:f.write(buf.getvalue().encode())
    else:
        assert (HERE/"results.csv").read_text()==buf.getvalue()
    print(buf.getvalue())
    if "--pack-r02" in sys.argv:pack("r02")
    if (ARCHIVE/"r02").exists():
        probes,design,_=read("r02")
        assert all(g[0]["seed"]<9805000 for g in probes)
        for name,col in zip(design["variants"],zip(*probes)):
            for k in ("wood","mat"):
                v=[r for r in col if r["kind"]==k]
                print(name,k,len(v),sum(r["ok"] for r in v),
                      sum((r["fall_pitch"] or 0)<0 for r in v),sum((r["fall_pitch"] or 0)>0 for r in v))
