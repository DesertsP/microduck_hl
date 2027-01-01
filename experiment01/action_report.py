"""Analysis only. Keep skill benchmarks, dynamic triggers and interlocks separate."""
import json,sys
from pathlib import Path
from collections import Counter,defaultdict
from .gait_report import counts,distribution
from .inference import interval


def measurement(rows):
    return {k:distribution([r[k] for r in rows if r.get(k) is not None])
            for k in ("body_force","foot_force","joint_speed","peak_speed","rms","jump","drift",
                      "slip","excess","over","tilt","end_tilt","force") if any(k in r for r in rows)}


def basic(rows):
    return dict(n=len(rows),passed=sum(r["success"] for r in rows),
        functional=sum(not r["errors"] and "truncated" not in r["hard"] for r in rows),
        hard=sum(bool(r["hard"]) for r in rows),
        hard_counts=Counter(x for r in rows for x in r["hard"]),
        errors=Counter(x for r in rows for x in r["errors"]))


def skill(rows):
    z=basic(rows)
    effects=[r["effect"] for r in rows if "effect" in r]
    z.update(ci95=interval(z["passed"],z["n"]),measure=measurement(rows),
        family=[basic([r for r in rows if r["family"]==i]) for i in range(4)],
        worlds={w:basic([r for r in rows if r["world"]==w]) for w in sorted(set(r["world"] for r in rows))},
        effects={k:distribution([float(r[k]) for r in effects if r.get(k) is not None])
            for k in sorted(set(k for r in effects for k,v in r.items() if isinstance(v,(float,int))))},
        sample_failures=[r["schedule"] for r in rows if not r['success']][:5],
        first45=Counter(str(r.get("p45")) for r in rows),
        violations={})
    for i in map(str,range(14)):
        m=[r['violations'][i] for r in rows if i in r.get('violations',{})]
        if m:
            z["violations"][i]=dict(cases=len(m),frames=sum(v[1] for v in m),max_rad=max(v[0] for v in m),
                                     longest=max(v[3] for v in m))
    name=rows[0]["skill"]
    if name=="sitstand":
        z["loaded"]=sum(r.get("loaded",0)>=20 for r in effects)
        z["passed_loaded"]=sum(r["success"] and r.get("effect",{}).get("loaded",0)>=20 for r in rows)
    if name=="from_seated":
        z["eligible"]=sum(r.get("eligible",False) for r in rows)
    if name=="ground_pick":
        z["reach"]=sum(r.get("miss")==0 for r in effects)
    if name.startswith("kick"):
        z["hit"]=sum(r["hit"] for r in effects)
        z["effective"]=sum("effect" in r and not set(r["errors"]).intersection(("contact","weak","direction"))
                            for r in rows)
    for label in ("roll","flight"):
        if name==("roulade" if label=="roll" else "hop_stable"):
            z["motion"]=sum("effect" in r and label not in r["errors"] for r in rows)
    z["target"]=z["hard"]==0 and z["passed"]>=.99*len(rows) and all(
        v["n"]>0 and v["passed"]>=.98*v["n"] for v in z["family"])
    return z


FAULTS={"missing":37,"write":77,"checksum":55,"interrupted":75,"deadline":45,"stale":0}


def rise(rows):
    fallen=[r for r in rows if r["tilt45"] is not None]
    mode=rows[0]["mode"]
    z=dict(n=len(rows),physical=sum(r["success"] for r in rows),confirmed=sum(r["confirmed"] for r in rows),
        masks=Counter(r["mask"] for r in rows),phase=Counter(r["phase"] for r in rows),
        reason=Counter(r["reason"] for r in rows),measure=measurement(rows),
        fall=len(fallen),detected=sum(r["detect"] is not None for r in rows),
        miss=sum(r["detect"] is None for r in fallen),
        extra=sum(r["detect"] is not None and r["tilt45"] is None for r in rows),
        recovered=sum(r["confirmed"] for r in fallen),
        onset=distribution([r["detect"]-r["tilt45"] for r in fallen if r["detect"] is not None]),
        entered=distribution([r["phase_ticks"]["2"] for r in rows if "2" in r["phase_ticks"]]),
        completion=distribution([r["phase_ticks"]["6"] for r in rows if r["confirmed"]]),
        peak=distribution([r["peak_tilt"] for r in rows]))
    if mode in FAULTS:
        z["interlock"]=sum(r["phase"]==7 and r["lock_tick"]==FAULTS[mode] for r in rows)
    if mode=="block":
        z["interlock"]=sum(r["held"]==500 and not r["started"] for r in rows)
    if mode=="release":
        z["no_early"]=sum(r["phase_ticks"].get("2",500)>=90 for r in rows)
    return z


def analyse(key):
    path=Path("runs")/key
    assert (path/"summary.json").exists()
    dest=Path("experiment01/evidence")/(key+"_actions")
    data=defaultdict(list)
    for line in (path/"stats.jsonl").open("rb"):
        r=json.loads(line)
        if r['task'] in ("skill","recovery"):
            data[r["group"],r["policy"]].append(r)
    plan=json.loads((path/"design.json").read_bytes())
    assert Counter((d["group"],p) for d in plan["cases"] if d["task"] in ("skill","recovery")
                   for p in d["policies"])=={k:len(v) for k,v in data.items()}
    result=dict(skills={},rise={},pairs={})
    title="正式盲测" if key=="official01" else "开发演练"
    text=[f"# {title} · 动作与恢复","",
        "技能使用共同交接条件。功能列保留触发越界保护的回合，仅剔除任务错误和截断。严格通过按全体计，原因可能重叠。压力组独立。详见同名 JSON 的分族、工况、效应、冲击、尾部、四格与超限分布。","",
        "| 组别 | 策略 | 严格通过 | 各族通过数 | 功能 | 硬失败 | 硬失败原因 | 任务错误 |",
        "|---|---|---:|---|---:|---:|---|---|"]
    other=["","## 四向恢复与保护","",
        "起身确认要求末段稳定且进入恢复完成态。轻推未倒无需起身。故障行检查规定帧锁定，阻塞行检查全程禁止，解除行检查未提前起身。检测时刻相对 45° 越阈的差可为负。","",
        "| 组别 | 总数 | 物理末稳 | 起身确认 | 超45° | 检出 | 越阈后恢复 | 联锁符合 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for (group,p),rows in data.items():
        if rows[0]["task"]=="recovery":
            m=result["rise"][group]=rise(rows)
            other.append(f'| {group} | {len(rows)} | {m["physical"]} | {m["confirmed"]} | {m["fall"]} | {m["detected"]} | {m["recovered"]} | {m.get("interlock",m.get("no_early","—"))} |')
            continue
        a=result["skills"][group+"/"+p]=skill(rows)
        if p!="code":
            base=data[group,"code"]
            assert [(r["seed"],r["world"],r["family"]) for r in base]==[(r["seed"],r["world"],r["family"]) for r in rows]
            result["pairs"][group+"/"+p]=Counter(f'{int(c["success"])}{int(b["success"])}' for c,b in zip(base,rows))
        fam="/".join(str(v["passed"]) for v in a["family"])
        text.append(f'| {group} | {p} | {a["passed"]}/{len(rows)} | {fam} | {a["functional"]} | {a["hard"]} | {counts(a["hard_counts"])} | {counts(a["errors"])} |')
    with dest.with_suffix(".json").open("x",encoding="utf8") as f:
        json.dump(result,f,allow_nan=False,indent=1)
    with dest.with_suffix(".md").open("x",encoding="utf8") as f:
        f.write("\n".join(text+other)+"\n")
    print(len(data),sum(map(len,data.values())),dest)

if __name__=="__main__":
    analyse(sys.argv[1])
