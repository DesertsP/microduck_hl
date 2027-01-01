"""Cross-check already scored panels. A missing evaluation is never a zero."""
from pathlib import Path
import argparse
import csv
from v2.check import require

ROOT=Path(__file__).resolve().parent


def load(path):
    with path.open(encoding="utf8",newline="") as f:
        return list(csv.DictReader(f))


def render():
    rows=load(ROOT/"groups.csv")
    source={(r["actor"],r["suite"],r["group"]):r for r in rows}
    require(len(rows)==len(source),"non-unique group")
    main=[r["actor"] for r in rows if r["suite"]=="main" and r["group"]=="all" and r["actor"]!="Q33"]
    for r in load(ROOT/"confirm37/groups.csv"):
        g=r["group"]
        parent=source["G37","second",g]
        require(all(r[k]==parent[k] for k in ("n","base_fall","base_pass","wood_pass"))
                and r["parent_fall"]==parent["fall"] and r["parent_pass"]==parent["passed"],
                "P37 supplement differs from F15")
        require(("P37","second",g) not in source,"duplicate P37")
        source["P37","second",g]=r
    extras={}
    for p in (ROOT/"filters",ROOT/"followup/filters"):
        for r in load(p/"groups.csv"):
            if r["profile"]=="all":
                require(extras.setdefault(r["actor"],r)==r,"baseline changed")
    def entry(a,p,g="all"):
        return extras.get(a) if p=="filter" else source.get((a,p,g))
    def show(a,p,g="all"):
        r=entry(a,p,g)
        if r is None:return "—"
        return f"{r['fall']} / {r['new_fall']}"
    def base(p,g):
        r=entry("S29H",p,g)
        return f"{int(r['base_fall']):,} / {int(r['n']):,}"
    def reduction(a,p):
        r=entry(a,p,"mat")
        if r is None:return "—"
        den=int(r["base_fall"])
        ratio=(den-int(r["fall"]))/den
        return f"{r['fall']} (−{100*ratio:.1f}%)" if ratio>=0 else f"{r['fall']} (+{-100*ratio:.1f}%)"
    order=["G33","G37","P33","P37","Q33R","GA","S29H","S29G","A05","B33","B37","B31","B36","B38","B42","B45M","R07","L00","M14"]
    require(set(main)==set(order),"missing or unexpected programs")
    clauses=["# 逐版防跌对照", "",
        "所有数字均为开发仿真。每格为 **该版跌倒数 / 相比同条件 q09 新增的跌倒数**。q09 行给出 **跌倒数 / 工况数**。横线表示未测，不能当成零。已知反例与一般样本分开，出现新增跌倒的程序仍记录优点和失败原因。", "",
        "| 版本 | 128 台主组 | 256 台第二组 | 压力 | 前进与手柄 | 滤波专项 | 短反例 | 补充反例 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|"]
    panels=["main","second","stresses","forward","filter","edge","sentinel"]
    clauses+=["| q09 | "+" | ".join(base(p,"all") for p in panels)+" |"]
    for a in order:
        clauses+=["| "+a+" | "+" | ".join(show(a,p) for p in panels)+" |"]
    clauses+=["", "## 标准垫与动作质量", "",
       "下表前两列只看各组标准垫跌倒次数及相对 q09 降幅。余下各列仅统计首组全部 4,480 对。滑移列按原先不超 50 mm、现在超过 50 mm 计数，单独发生不取消防跌收益。完整救回列依次按原规则、滑移分级、只剥离滑移否决计数。", "",
       "| 版本 | 标准垫首组 | 标准垫第二组 | 全地面免跌 | 完整救回 | 新滑移 | 原通过丢失 | 木地原通过改变 |",
       "|---|---:|---:|---:|---:|---:|---:|---:|",
       f"| q09 | {base('main','mat')} | {base('second','mat')} | — | — | — | — | — |"]
    for a in order:
        r=entry(a,"main")
        clauses.append(f"| {a} | {reduction(a,'main')} | {reduction(a,'second')} | {r['rescued']} | {r['full_rescue']} / {r['graded_full']} / {r['no_slide_veto_full']} | {r['new_slide_flag']} | {r['lost']} | {r['protected']} |")
    clauses+=["", "## 条件与限制", "",
          "- 第二组中 P37 为事后追加的 8,960 条物理回合，与原批次 F15 的 q09 和 G37 在相同条件下直接对照。见[补充结果](confirm37/groups.csv)与[风险明细](confirm37/risks.csv)。",
          "- 首组与第二组每台含 35 个指令和地面组合。两组均从初态全量运行。第二组含原先指定的五个研究版本、后补的 P37 与 q09。两组均不属于原独立验收。",
          "- 压力覆盖供电、装配、驱动和地面变化。前进含 10 m、手柄序列、长站和起停。短反例与补充反例取自已发现的风险，不代表总体概率。另有未参加首组的对照见[完整逐批统计](RESULTS.md)。",
          "- 滤波专项选择先前扩域的 4 个设置，共 128 台 × 7 地面 × 2 速度 × 4 条件。均为执行 30 ms，分别搭配额外 20 ms IMU 滞后、三点中值、中值与低压强压降、后者再叠加停令漏读。q09 和 S29H 复用[已有扩域记录](../interaction/README.md)，不重复计入仿真量。",
          "- [第一批滤波](filters/groups.csv) · [新增风险](filters/risks.csv) · [第二批滤波](followup/filters/groups.csv) · [新增风险](followup/filters/risks.csv)。其他门槛、变化和参数见[明细](RESULTS.md)。",
          "- Q33 存在[历史状态冲突](REPAIR.md)，排除出本表。Q33R 是修正后的独立程序。其他版本的风险和成绩也只归属于各自的完整程序，没有合并为一个新冻结包。"]
    return ("\n".join(clauses)+"\n").encode()


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--write",action="store_true")
    args=p.parse_args()
    content=render()
    path=ROOT/"OVERVIEW.md"
    if args.write:
        with path.open("xb") as f:f.write(content)
    else:require(path.read_bytes()==content,"overview changed")
    print("Verified fall-first summary")
