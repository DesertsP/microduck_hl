"""Verify the archived pairs, then tabulate metrics. Does not import the simulator."""
from .gate import load, audit
from pathlib import Path
from collections import Counter,defaultdict
import numpy as np
import json
import argparse

def rate(rows,field):
    return sum(bool(r[field]) for r in rows)

def interval(pairs):
    # Resample whole machines, keep all observations of each sampled machine.
    c=defaultdict(list)
    for a,b in pairs:c[a['seed']].append(int(b['fall'])-int(a['fall']))
    d=np.array([sum(v) for v in c.values()])
    n=np.array([len(v) for v in c.values()])
    i=np.random.default_rng(176).integers(len(d),size=(10000,len(d)))
    bs=d[i].sum(axis=1)/n[i].sum(axis=1)
    return [round(float(x),2) for x in 100*np.percentile(bs,[2.5,97.5])]

def metrics(rows):
    def q(key,p=95):
        v=[r[key] for r in rows if r[key] is not None]
        return round(float(np.percentile(v,p)),4) if v else None
    return dict(n=len(rows),passed=rate(rows,'success'),fall=rate(rows,'fall'),hard=rate(rows,'hard'),
        refused=rate(rows,'refused'),limits=sum("limit" in r["hard"] for r in rows),
        over_ticks=sum(r["over_ticks"] for r in rows),max_excess=max(r["excess"] for r in rows),
        completion=round(rate(rows,'success')/len(rows),5),elapsed_p05=q("elapsed",5),
        stable10_p05=q("seconds_before10",5),tilt=q('tilt'),slip=q('slip_mm'),stop=q('stop_mm'),
        stops=sum(r['stop_mm'] is not None for r in rows),onset=q("onset"),
        vx=q('vx_err'),vy=q('vy_err'),omega=q('turn_err'),torque_sq=q('power_proxy'),jump=q('jump'),
        crossed=rate(rows,'edge'),straddled=rate(rows,'straddle'),
        first10=sum(r['first10'] is not None for r in rows),
        advanced=sum(r['advanced30'] is True for r in rows),
        errors=Counter(e for r in rows for e in r["errors"]+r["hard"]))

def compare(g,name):
    a=[p['code'] for p in g];b=[p[name] for p in g]
    x=[(u,v) for u,v in zip(a,b)]
    return dict(changed=sum(u['trajectory']!=v['trajectory'] for u,v in x),
        saved=sum(u['fall'] and not v['fall'] for u,v in x),new_fall=sum(v['fall'] and not u['fall'] for u,v in x),
        lost=sum(u['success'] and not v['success'] for u,v in x),
        gained=sum(v['success'] and not u['success'] for u,v in x),
        trigger=rate(b,"trigger"),risk_end=sum(r["alpha_end"]>0 for r in b),
        delta_fall_pp_95=interval(x))

def transition(rows):
    kind=rows[0]["kind"]
    def ordered(r):
        a,b=r["first_hard"],r["first_soft"]
        if a is None or b is None:return False
        return a<b if kind=="enter" else b<a
    done=[r for r in rows if ordered(r)]
    back=[r for r in done if r["back_on_hard"] is not None and r["trigger"]>0]
    return dict(n=len(rows),ordered=len(done),fall=rate(done,"fall"),passed=rate(done,"success"),
            straddle=rate(rows,"straddle"),phase=Counter(str(r["entry_side" if kind=="enter" else "exit_side"]) for r in done),
            back_active=len(back),still_active=sum(r['alpha_end']>0 for r in back),
            back_failed=rate(back,'fall'))

def table(path):
    design,name,groups,_=load(path)
    out={"candidate":name,"wood":audit(path)["counts"],"by":{}}
    parts=defaultdict(list)
    for k,g in sorted(groups.items()):
        r=g['code']
        for tag in ["overall","ground/"+r['kind'],"stress/"+r['stress'],
                    "task/"+r['task'],r['kind']+"/family"+str(r["family"]),
                    r['kind']+"/"+r['task'],r['kind']+"/"+r['stress'],
                    "time/"+str(r["lag"])+"-"+str(r['imu'])]:
            parts[tag].append(g)
    for k,pg in sorted(parts.items()):
        out["by"][k]={actor:metrics([q[actor] for q in pg]) for actor in design["variants"]}
        out["by"][k]["pair"]=compare(pg,name)
        if k in ("ground/enter","ground/exit"):
            out.setdefault('boundaries',{})[k]={a:transition([q[a] for q in pg]) for a in ['code',name]}
    return out

def report(batches):
    lines=["# 分组复核表","","每行按预设工况计数，保留未到边界和提前终止。时间列为首次达 10° 前时长 P05，未达者记实际观察时长。其余连续值为 P95，起步和停距仅统计有观测的样本。速度误差为机体系 0.4 秒窗口 RMS。负载为各轴扭矩平方和的时间均值，非功耗。落地干预和实物性能不能由本表推断。"]
    for folder in batches:
        d=table(folder); a=d['candidate']
        lines+=["",f"## {folder.name}","",
            "| 地面 | 策略 | 通过/例数 | 跌 | 硬失败 | 请求越界 | 秒 | 倾角° | 滑移 mm | 起步 s | 停距 mm (n) | vx / vy / ω 误差 | 负载 | 最大单帧变化 rad |",
            "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
        for k,pos in d["by"].items():
            if not k.startswith('ground/'):continue
            for actor,r in pos.items():
                if actor=='pair':continue
                values=[k.split('/')[1],actor,f"{r['passed']}/{r['n']}",r['fall'],r['hard'],r['limits'],r['stable10_p05'],r['tilt'],r['slip'],r['onset'],f"{r['stop']} ({r['stops']})",f"{r['vx']} / {r['vy']} / {r['omega']}",r['torque_sq'],r['jump']]
                lines.append("| "+" | ".join("—" if v is None else str(v) for v in values)+" |")
        lines+=["",f"相对 q09 的 {a} 配对变化。区间按虚拟个体整体重采样 10,000 次，仅作描述。无差异时区间会退化为零，不能解释为零风险。","",
            "| 地面 | 轨迹不同 | 免跌 / 新跌 | 新通过 / 丢失通过 | 跌倒变化 95% 区间（百分点） | 最弱族通过数 |",
            "|---|---:|---:|---:|---:|---:|"]
        for k,pos in d["by"].items():
            if not k.startswith('ground/'):continue
            g=k.split('/')[1];p=pos['pair']
            f=[(r[a]['completion'],i,r[a]['passed'],r[a]['n']) for i in range(4) if (r:=d['by'].get(g+'/family'+str(i)))]
            _,i,u,v=min(f)
            lines.append(f"| {g} | {p['changed']} | {p['saved']} / {p['new_fall']} | {p['gained']} / {p['lost']} | {p['delta_fall_pp_95']} | {i} 族 {u}/{v} |")
    return "\n".join(lines)+"\n"

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("folders",type=Path,nargs="+")
    p.add_argument("--json",action="store_true")
    a=p.parse_args()
    print(json.dumps({f.name:table(f) for f in a.folders},ensure_ascii=False,indent=1) if a.json else report(a.folders),end="")

