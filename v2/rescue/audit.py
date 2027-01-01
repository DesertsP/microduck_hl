"""Regenerate fall-first views from completed, paired development records."""
import argparse
from collections import Counter, defaultdict
import csv
import io
import json
from pathlib import Path
from v2 import check
from v2.check import digest, require
from v2.slip.scenario.review import band

HERE=Path(__file__).resolve().parent
V2=HERE.parent
ALIAS={"l15":"A05","l00":"L00","r07":"R07"}
SECTIONS={"main":"主面板","second":"第二组","stresses":"压力","forward":"前进",
          "edge":"短反例","sentinel":"补充反例"}


def encode(rows):
    if not rows:
        return b""
    f=io.StringIO(newline="")
    w=csv.DictWriter(f,list(rows[0]),lineterminator="\n")
    w.writeheader()
    w.writerows(rows)
    return f.getvalue().encode()


def rescore(r,hi):
    # All non-slide failures and inability to walk remain failures.
    if r["success"]:
        return 1
    if not ("slide" in r["hard"] and 50 < r["slip_mm"] <= hi):
        return 0
    return int(not (r["refused"] or r["fall"] or r["errors"] or set(r["hard"])-{"slide"}))


def metrics(a,b):
    c=Counter(check.pair(a,b))
    for r in (a,b):
        require(("slide" in r["hard"])==(r["slip_mm"]>50), "slide flag and amount differ")
    hard=check.flags(b)-check.flags(a)-{"slide"}
    c["other_veto"]=bool(hard-{"fall"})
    c["blocked"]=int(bool(hard) or c["protected"] or c["new_jump"])
    c["wood_pass"]=a["kind"]=="wood" and a["success"]
    c["new_80"]=a["slip_mm"]<=80<b["slip_mm"]
    c["new_100"]=a["slip_mm"]<=100<b["slip_mm"]
    for i in range(5):
        c[f"band{i}"]=band(b["slip_mm"])==i
    for name,hi in (("graded",100),("no_slide_veto",float("inf"))):
        c["base_"+name]=rescore(a,hi)
        c[name]=rescore(b,hi)
        c[name+"_full"]=int(a["fall"] and c[name])
    return c


def read_batches(paths):
    complete={}
    programs={}
    baseline={}
    for p in paths:
        d,g,e=check.read(p)
        require(d["batch"]==p.name and d["stage"]=="development" and not d["reference"], "not a development pair")
        require(all(9610000<=s<9670000 for s,*_ in g),"reserved seed")
        panel=d.get("panel","main")
        require(panel in SECTIONS,"bad panel")
        if d.get("inputs"):
            from .repaired import versions
            codes=versions(list(d["inputs"]))
            for n,(src,values) in codes.items():
                require(digest(src.encode())==d["inputs"][n][-1] and d["variants"][n]==values,"program mismatch")
        ref={k:r["code"]["trajectory"] for k,r in g.items()}
        if panel in baseline:
            require(baseline[panel]==ref, "q09 changed between paired tests")
        baseline[panel]=ref
        for actor,knobs in d["variants"].items():
            if not knobs:
                continue
            a=ALIAS.get(actor,actor)
            h=d["inputs"][actor][-1] if d.get("inputs") else d["controller"]
            require(programs.setdefault(a,(h,knobs))==(h,knobs),"same name, different program")
            require((panel,a) not in complete,"duplicate panel")
            complete[panel,a]=(p.name,[(r["code"],r[actor]) for r in g.values()])
    return programs,complete


def tables(paths):
    versions,complete=read_batches(paths)
    rows,events=[],[]
    for (panel,name),(batch,pairs) in complete.items():
        by=defaultdict(Counter)
        for a,b in pairs:
            c=metrics(a,b)
            for key in ["all",a["kind"],a["task"],"F"+str(a["family"])]:
                by[key].update(c)
            if c["blocked"] or c["lost"] or c["new_slide_flag"] or c["new_80"] or c["new_100"]:
                events.append(dict(batch=batch,suite=panel,actor=name,seed=a["seed"],task=a["task"],kind=a["kind"],
                    stress=a["stress"],old_fall=int(a["fall"]),fall=int(b["fall"]),new_fall=c["new_fall"],
                    other_veto=int(c["other_veto"]),protected=c["protected"],lost=c["lost"],jump=c["new_jump"],
                    new_flags="|".join(sorted(check.flags(b)-check.flags(a))),base_mm=a["slip_mm"],new_mm=b["slip_mm"],
                    first_trigger=b["first_trigger"],first10=b["first10"],base_errors="|".join(a["errors"]),
                    errors="|".join(b["errors"]),old_trace=a["trajectory"],new_trace=b["trajectory"]))
        for group,c in by.items():
            cols=("n base_fall fall rescued new_fall full_rescue graded_full no_slide_veto_full other_veto "
                  "new_jump wood_pass protected blocked base_pass passed gained lost base_graded graded "
                  "base_no_slide_veto no_slide_veto base_cross cross changed new_slide_flag new_80 new_100 "
                  "band0 band1 band2 band3 band4").split()
            rows.append(dict(batch=batch,suite=panel,actor=name,group=group,**{k:int(c[k]) for k in cols}))
    doc=["# 防跌优先的开发复评", "",
         "所有版本分别从相同初态闭环运行，按整条 q09 轨迹哈希核对跨批次配对。下表的“新跌”逐对统计，不能用其他机器上救回的数量抵消。木地原通过样本的轨迹更改和新增的非滑移保护问题仍逐项审查。详见[研发规则](RULES.md)。", "",
         "“救回”三列依次为原来跌倒后来免跌、免跌且按原标准完整通过、免跌且按滑移分级完整通过。通过三列分别按原 50 mm、分级 100 mm 和仅移除滑移否决，保留其他失败。新增滑移三列是从下方或等于界线变为超过 50 / 80 / 100 mm，三项可重叠。", "",
         "各面板分别报告。反例是已经发现过问题的开发条件，不能从中估计总体风险。压力和前进也只对部分版本执行。不得用不同版本的最佳数字拼接，不能从本复评改变独立验收。"]
    doc+=["", "**Q33 为已确认的实现缺陷对照**，不参加选优。它的角速度状态与振动历史重叠。Q33R 单独分配状态、重新仿真。具体见[修正记录](REPAIR.md)。"]
    for panel,caption in SECTIONS.items():
        entries=[r for r in rows if r["suite"]==panel and r["group"]=="all"]
        if not entries:continue
        ref=entries[0]
        doc+=["", "## "+caption, "",
              f"各版 {ref['n']:,} 对。q09 跌 {ref['base_fall']} 次，原通过 / 分级通过 / 仅移除滑移否决为 {ref['base_pass']} / {ref['base_graded']} / {ref['base_no_slide_veto']}。木地原通过 {ref['wood_pass']} 条。", "",
              "| 批次 | 版本 | 跌倒 | 新跌 | 标准垫跌倒 | 救回三列 | 木地变化 / 其他保护 / 突变 | 新增滑移 | 通过三列 |",
              "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
        for r in sorted(entries,key=lambda r:(r["new_fall"],r["blocked"],r["fall"],r["actor"])):
            mat=next((z for z in rows if z["actor"]==r["actor"] and z["suite"]==panel and z["group"]=="mat"),None)
            val=f"{mat['base_fall']} → {mat['fall']}" if mat else "—"
            doc.append(f"| [{r['batch']}](../evidence/{r['batch']}/) | {r['actor']} | {r['fall']} | {r['new_fall']} | {val} | {r['rescued']} / {r['full_rescue']} / {r['graded_full']} | {r['protected']} / {r['other_veto']} / {r['new_jump']} | {r['new_slide_flag']} / {r['new_80']} / {r['new_100']} | {r['passed']} / {r['graded']} / {r['no_slide_veto']} |")
    doc+=["","[分地面、指令和机器族](groups.csv) · [新增风险和原通过丢失](risks.csv) · [版本与参数](programs.json) · [复算](audit.py)", "",
          "多程序批次的 design.json 中 inputs 记录父批次、原参数名和代码指纹。通过 [程序索引](competition.py) 和 [转后收步](guarded.py) 重建并逐项比较。单程序批次直接封存源码。每个版本的首次进入和作用范围可能不同，不能仅凭是否在同一时间介入断定控制原理。"]
    return {"groups.csv":encode(rows),"risks.csv":encode(events),"programs.json":(json.dumps(versions,sort_keys=True,indent=2)+"\n").encode(),
            "RESULTS.md":("\n".join(doc)+"\n").encode()}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--write",action="store_true")
    args=p.parse_args()
    names=[r["batch"] for r in csv.DictReader((V2/"EXPERIMENT_REGISTRY.csv").open(encoding="utf8"))
           if r["batch"].startswith("F") and r["batch"][1:2].isdigit()]
    require(names,"no comparison panels")
    for name,data in tables([V2/"evidence"/n for n in names]).items():
        target=HERE/name
        if args.write:
            with target.open("xb") as f:
                f.write(data)
        else:require(target.read_bytes()==data,"difference "+name)
    print("verified",names)


if __name__=="__main__":
    main()
