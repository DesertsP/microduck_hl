"""Produce disaggregated walk summaries from sealed paired results. No simulation."""
from pathlib import Path
from collections import defaultdict, Counter
import json, sys
import numpy as np
from . import inference as ci, plan

def distribution(xs):
    if not xs:
        return {"n":0}
    return dict(n=len(xs), **dict(zip(("min","p05","median","p95","p99","max"),
               map(float,np.percentile(xs,[0,5,50,95,99,100])))))

def extra(rows):
    a = dict()
    for k in ("jump","eff_jump","base_net","jitter","rms_speed","rms_demand","travel_s","final_y",
              "final_yaw","peak_lateral","yaw95","stop","slip","tilt","excess"):
        vals=[r[k] for r in rows if r.get(k)!=None]
        if vals:
            a[k]=distribution(vals)
    if rows[0]["task"]=="omni":
        a["gain"] = {name:distribution([seg["gain"][j] for r in rows
                        for seg in r.get("segments",[]) if seg["gain"][j] is not None])
                        for j,name in enumerate(("vx","vy","yaw_rate"))}
    if rows[0]["task"]=="stand":
        for k in ("slip_all","foot_net","contacts","load95"):
            a[k]=distribution([max(r[k]) for r in rows])
        a["slide_partition"]={}
        for bad in (False,True):
            sub=[r for r in rows if ("slide" in r["hard"])==bad]
            a["slide_partition"][str(bad)]={k:distribution([max(r[k]) if isinstance(r[k],list)
                else r[k] for r in sub if r.get(k)!=None])
                for k in ("slip","foot_net","base_net","contacts","jitter","load95","rms_demand")}
    if rows[0]["task"]=="cycle":
        for k in ("single","double"):
            a[k]=sum(r[k] for r in rows)
        a["full"]=sum(r["single"]+r["double"]==50 for r in rows)
    if rows[0]["task"]=="long":
        a["zones"]=sum(all(r["zones"]) for r in rows)
    a["functional"]=sum(not r["errors"] for r in rows)
    a["failures"]=[r["schedule"] for r in rows if not r["success"]][:8]
    return a

def metric(rows,threshold=.50):
    a=ci.summary(rows,threshold)
    fam=[ci.summary([r for r in rows if r["family"]==i],threshold) for i in range(4)]
    assert all(q["n"]*4==len(rows) for q in fam)
    a["family"]=fam
    a["target"]=a["hard"]==0 and a["rate"]>=.99 and min(v["rate"] for v in fam)>=.98
    if threshold==.50:
        a["extra"]=extra(rows)
    return a

def counts(rec):
    return " ".join(f"{k}×{v}" for k,v in sorted(rec.items(),key=lambda t:-t[1])) or "—"

def analyse(key,reps=10000):
    root=Path("runs") / key
    dest=Path("experiment01/evidence") / (key+"_walk")
    assert (root/"summary.json").is_file()
    batches=defaultdict(lambda:defaultdict(list))
    for l in (root/"stats.jsonl").open("rb"):
        r=json.loads(l)
        if r["task"] in ("short","long","stand","cycle","omni"):
            batches[r["group"]][r["policy"]].append(r)
    design=json.loads((root/"design.json").read_bytes())
    planned=Counter((q['group'],p) for q in design["cases"] if q['group'] in batches for p in q['policies'])
    assert planned=={(g,p):len(v) for g,actors in batches.items() for p,v in actors.items()}
    data={}
    title="正式盲测" if key=="official01" else "开发演练"
    lines=[f"# {title} · walk 分组记录","",
        f"批次 {key}。每行按同一个体配对，百分比区间为双侧 95% 精确二项区间。硬失败以回合去重，原因可重叠。功能列仅检查任务错误，包含触发保护的回合。四族顺序按原登记编号 0–3。", "",
        "| 任务 | 策略 | 通过/总数 | % [95%] | 各族通过数 | 硬失败 | 硬失败原因 | 任务错误 | 功能 |",
        "|---|---|---:|---:|---|---:|---|---|---:|"]
    pairs=[]
    for g,actors in batches.items():
        z=data[g]={"actors":{},"pairs":{}}
        for k,rows in actors.items():
            base=actors["code"]
            assert [(r["seed"],r["pair"]) for r in base]==[(r["seed"],r["pair"]) for r in rows]
            a=z["actors"][k]=metric(rows)
            if g.startswith("long"):
                a["advanced"]=metric(rows,.30)
                assert a["advanced"]["pass"]==sum(r["advanced30"] for r in rows)
            fam="/".join(str(m["pass"]) for m in a["family"])
            lo,hi=a["ci95"]
            lines.append(f'| {g} | {k} | {a["pass"]}/{a["n"]} | {100*a["rate"]:.2f} [{100*lo:.2f}, {100*hi:.2f}] | {fam} | {a["hard"]} | {counts(a["hard_counts"])} | {counts(a["errors"])} | {a["extra"]["functional"]} |')
            if k not in ("export","execution"):
                continue
            b=z["pairs"][k]=ci.pairs(base,rows)
            if g.startswith("short"):
                b["full"]=ci.paired_bootstrap(base,rows,reps=reps)
                b["strict"]=ci.paired_bootstrap(base,rows,reps=reps,strict=True)
            pairs.append(f'| {g} | {k} | {b["code_only"]} | {b["onnx_only"]} | {b["both"]} | {b["neither"]} | {100*b["difference"]:.3f} | {100*b["lower"]:.3f} |')
    lines+=["","## 配对结果","","成功率差取候选减对照，单位为百分点。下界沿用登记的单侧 95% 保守算法。完整连续指标、族别、进阶口径与重采样区间查同名 JSON。","",
        "| 任务 | 对照 | 仅代码 | 仅对照 | 均过 | 均失败 | 差 | 下界 |",
        "|---|---|---:|---:|---:|---:|---:|---:|",*pairs]
    with dest.with_suffix(".json").open("x",encoding="utf8") as f:
        json.dump(data,f,ensure_ascii=False,allow_nan=False,indent=1)
    with dest.with_suffix(".md").open("x",encoding="utf8") as f:
        f.write("\n".join(lines)+"\n")
    print(len(batches),sum(planned.values()),dest)

if __name__=="__main__":
    analyse(sys.argv[1],*map(int,sys.argv[2:]))
