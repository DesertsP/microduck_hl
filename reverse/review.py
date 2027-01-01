"""Recompute archived numbers, paired attrition and independent forward veto."""
from collections import Counter,defaultdict
from hashlib import sha256
from pathlib import Path
import argparse,gzip,itertools,json
import numpy as np

ROOT=Path(__file__).resolve().parent
EVIDENCE=ROOT/"evidence"
KEY=("seed","task","kind","stress")

def load(batch):
    path=EVIDENCE/batch
    info=json.loads((path/"design.json").read_text())
    end=json.loads((path/"complete.json").read_text())
    file=path/"stats.jsonl.gz"
    assert sha256(file.read_bytes()).hexdigest()==end["gzip"]
    data=[json.loads(x) for x in gzip.open(file)]
    assert end["n"]==len(data)==len(info["cases"])*len(info["actors"])
    assert len(set(map(tuple,info["cases"])))==len(info["cases"])
    rows=defaultdict(dict)
    for key,group in zip(itertools.product(info["cases"],info["actors"]),data,strict=True):
        assert key==([group[k] for k in KEY],group["actor"])
        assert group["success"]==not_failed(group)
        rows[group["actor"]][tuple(key[0])]=group
    return rows

def not_failed(row):
    return not(row["hard"] or row["errors"])

def stats(v):
    def p(k,n=95):
        a=[r[k] for r in v if r[k] is not None]
        return round(float(np.percentile(a,n)),5) if a else None
    def count(k):return sum(bool(r[k]) for r in v)
    return dict(n=len(v),passed=count("success"),hard=count("hard"),fall=count("fall"),first2=count("fall_first2"),
        no_switch=sum(r["first_switch_s"] is None for r in v),latency95=p("first_switch_s"),
        first_stance=dict(Counter(str(r["first_side"]) for r in v)),
        errors=dict(Counter(k for r in v for k in r["errors"]+r["hard"])),
        crossed=count("edge"),complete_distance=sum(r["back_m"] is not None for r in v),
        median_back_m=p("back_m",50),median_back_mps=p("back_v",50),median_post_m=p("post_m",50),
        p95={k:p(k) for k in ("early_tilt","tilt","slip_mm","stop_mm","first_jump","jump","vx_err","post_tilt","power_proxy")},
        stops=sum(r["stop_mm"] is not None for r in v))

def paired(by,keys,name="fast"):
    base=[by["code"][k] for k in keys]
    rev=[by[name][k] for k in keys]
    delta=defaultdict(list)
    for a,b in zip(base,rev,strict=True):
        assert all(a[k]==b[k] for k in (*KEY,"lag","imu","drop_schedule","surface","commanded_m"))
        delta[a["seed"]].append(int(b["success"])-int(a["success"]))
    def which(f):
        return [k for k,a,b in zip(keys,base,rev,strict=True) if f(a,b)]
    dr=np.asarray([sum(x) for x in delta.values()])
    n=np.asarray([len(x) for x in delta.values()])
    sample=np.random.default_rng(4719).integers(len(dr),size=(4096,len(dr)))
    diff=100*dr[sample].sum(1)/n[sample].sum(1)
    return dict(code=stats(base),trial=stats(rev),seeds=len(dr),
        delta_pass_pp_cluster95=np.round(np.percentile(diff,[2.5,97.5]),3).tolist(),
        same=sum(a["trajectory"]==b["trajectory"] for a,b in zip(base,rev,strict=True)),
        new_fall=which(lambda a,b:b["fall"] and not a["fall"]),
        new_hard=which(lambda a,b:bool(b["hard"]) and not a["hard"]),
        lost=which(lambda a,b:a["success"] and not b["success"]),
        gained=which(lambda a,b:b["success"] and not a["success"]),
        post_fail=which(lambda a,b:a["post_m"] is not None and .16<=a["post_m"]<=.72
                       and (b["post_m"] is None or not .16<=b["post_m"]<=.72)),
        new_return_fall=which(lambda a,b:b["fall"] and b["ticks"]>175 and
                              a["task"] in ("return","returnLight") and not a["fall"]))

def report():
    result={}
    for batch in ("dev","refine"):
        by=load(batch)
        result[batch]={}
        for name,rows in by.items():
            keys=list(rows)
            result[batch][name]=dict(total=stats(list(rows.values())),
                wood=stats([r for r in rows.values() if r["kind"]=="wood"]),
                lost=len(paired(by,keys,name)["lost"]))
    by=load("test")
    assert tuple(by)==("code",json.loads((ROOT/"choice.json").read_text())["name"])
    keys=list(by["code"])
    groups=defaultdict(list)
    for key in keys:
        seed,task,kind,stress=key
        if seed<9901040:
            groups[kind].append(key)
            groups[f"{kind}_{task}"].append(key)
            groups[f"{kind}_family{seed%4}"].append(key)
            if isinstance(task,int) and 21<=task<=41 or task=="jitter":groups[kind+"_light"].append(key)
            if task in ("return","returnLight"):groups[kind+"_returns"].append(key)
        else:
            groups[f"{kind}_stress_{stress}"].append(key)
            if task in ("return","returnLight"):
                groups[f"{kind}_stress_returns"].append(key)
        if task in ("return","returnLight"):
            groups[f"{kind}_all_{task}"].append(key)
    result["test"]={k:paired(by,v) for k,v in groups.items()}
    fwd=[key for key in keys if key[2]=="wood" and key[1] in ("return","returnLight")]
    r=paired(by,fwd)
    result["wood_return_equal"]=r["same"]==len(fwd)
    result["wood_return"]=r
    return result

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--save",action="store_true")
    a=p.parse_args()
    path=ROOT/"results.json"
    data=report()
    if a.save:
        with path.open("x",encoding="ascii") as f:json.dump(data,f,separators=(',',':'))
    else:assert json.loads(path.read_text())==json.loads(json.dumps(data))
    print("verified; wood return equal",data["wood_return_equal"])
