"""Check the committed A/B snapshot and recompute sensitivity tables offline."""
import argparse
import csv
import gzip
import io
import json
import statistics
from collections import Counter, defaultdict, namedtuple
from .extract import HERE, DATA, CASES, FIELDS, require, sha

DIGEST = "8dfc5a36ee91da86321f5d34b9f58604003ecc620d77f6d8f0346007f2244b39"
Score = namedtuple("Score", FIELDS)
Case = namedtuple("Case", "batch key base new rerun same")
BANDS = ("le30", "30_50", "50_80", "80_100", "gt100")


def grade(r):
    """Original strict, slide >100 hard, omit slide only. All other failures persist."""
    other = bool(r.errors or set(r.hard) - {"slide"})
    return not (r.hard or r.errors), not other and r.slip_mm <= 100, not other


def flags(r):
    active = set(r.hard)
    if r.refused:
        active.add("refused")
    if "truncated" in r.errors and not active:
        active.add("unexplained_truncation")
    return active


def band(mm):
    return sum(mm > x for x in (30, 50, 80, 100))


def changed(c):
    a, b = c.base, c.new
    p, q = grade(a), grade(b)
    af, bf = "fall" in a.hard, "fall" in b.hard
    fresh = flags(b) - flags(a)
    wood = c.key[2] == "wood" and p[0]
    cross = a.cross_complete is not None and b.cross_complete is not None
    values = dict(n=1, reruns=int(c.rerun), changed=int(not c.same), base_falls=int(af),
                  falls=int(bf), saved=int(af and not bf), new_falls=int(bf and not af),
                  wood_protected=int(wood), wood_changed=int(wood and not c.same),
                  new_other_hard=int(bool(fresh - {"slide", "fall"})),
                  new_jump=int(b.jump > .3900002 and b.jump > a.jump + 1e-7),
                  new_50=int(a.slip_mm <= 50 < b.slip_mm),
                  new_80=int(a.slip_mm <= 80 < b.slip_mm),
                  new_100=int(a.slip_mm <= 100 < b.slip_mm),
                  base_80_100=int(80 < a.slip_mm <= 100),
                  base_over100=int(a.slip_mm > 100),
                  cross_n=int(cross), base_cross=int(cross and a.cross_complete),
                  cross=int(cross and b.cross_complete))
    for i, name in enumerate(("50", "100", "omit")):
        values["base_pass_" + name] = int(p[i])
        values["pass_" + name] = int(q[i])
        values["full_rescue_" + name] = int(af and q[i])
        values["lost_" + name] = int(p[i] and not q[i])
        values["gained_" + name] = int(not p[i] and q[i])
    values["q09_" + BANDS[band(a.slip_mm)]] = 1
    values["code_" + BANDS[band(b.slip_mm)]] = 1
    return values


def yield_sets(dataset):
    base = {k: {tuple(r[:4]): Score(*r[4:]) for r in v["scores"]} for k, v in dataset["base"].items()}
    for name, (actor, labels) in CASES.items():
        pairs = []
        parent = None
        for label in labels.split():
            batch = dataset["batches"][label]
            info = (batch["source"], batch["knobs"])
            require(parent is None or parent == info, label)
            require(batch["actor"] == actor and len(info[1]) == 12, label)
            parent = info
            control = base[batch["cohort"]]
            actions = {tuple(r[:4]): (r[4], Score(*r[5:])) for r in batch["reruns"]}
            require(len(actions) == len(batch["reruns"]) and actions.keys() <= control.keys(), label)
            # Route A screened selected cases only. Its unobserved pairs stay unknown.
            for k in sorted(actions if name.startswith("A") else control):
                same, candidate = actions.get(k, (True, control[k]))
                pairs.append(Case(label, k, control[k], candidate, k in actions, same))
        require(len(pairs) == len({c.key for c in pairs}), "overlapping cohorts")
        yield name, pairs


def grouping(c):
    s, task, kind, stress = c.key
    yield "all"
    yield "ground/" + kind
    yield "family/" + str(s % 4)
    yield "task/" + task
    if kind == "mat":
        yield "mat/" + task
    if stress != "base":
        yield "stress/" + stress
    yield "batch/" + c.batch
    yield "batch/" + c.batch + "/" + kind


def med(values):
    return round(statistics.median(values), 4) if values else ""


def describe(name, subset, tally, group):
    c = dict(version=name, scope=subset, machines=len({p.key[0] for p in group}), **tally)
    for who in ("q09_", "code_"):
        for tier in BANDS:
            c.setdefault(who + tier, 0)
    for col in ("stop_mm", "power_proxy", "steps", "dx"):
        shared = [(getattr(p.base, col), getattr(p.new, col)) for p in group
                  if getattr(p.base, col) is not None and getattr(p.new, col) is not None]
        c[col + "_n"] = len(shared)
        c["q09_" + col + "_median"] = med([a for a, _ in shared])
        c["code_" + col + "_median"] = med([b for _, b in shared])
    return c


def pct(r):
    if not r["base_falls"]:
        return "—"
    return f"{100*(r['base_falls']-r['falls'])/r['base_falls']:.1f}%"


def failure_row(name, case, diff):
    a, b = case.base, case.new
    seed, task, kind, stress = case.key
    return dict(version=name, batch=case.batch, seed=seed, task=task, ground=kind, stress=stress,
                old_mm=a.slip_mm, new_mm=b.slip_mm, old_hard=" ".join(a.hard),
                new_hard=" ".join(b.hard), old_errors=" ".join(a.errors), new_errors=" ".join(b.errors),
                old_steps=a.steps, new_steps=b.steps, old_stop_mm=a.stop_mm, new_stop_mm=b.stop_mm,
                **{k: diff[k] for k in ("new_falls", "saved", "wood_changed", "new_other_hard", "new_jump",
                                        "new_50", "new_80", "new_100", "lost_50", "lost_100", "lost_omit")})


def render_csv(rows):
    out = io.StringIO()
    table = csv.DictWriter(out, fieldnames=list(rows[0]), lineterminator="\n")
    table.writeheader()
    table.writerows(rows)
    return out.getvalue()


def tables(data):
    summary, exceptions, sources = [], [], []
    for label, batch in data["batches"].items():
        ref = batch["cohort"]
        sources.append(dict(batch=label, variant=batch["actor"], source_sha256=batch["source"],
                            knobs=json.dumps(batch["knobs"], separators=(",", ":")),
                            reruns=len(batch["reruns"]), stats_sha256=batch["sha256"],
                            baseline=ref, baseline_sha256=data["base"][ref]["sha256"]))
    for name, pairs in yield_sets(data):
        groups = defaultdict(list)
        tally = defaultdict(Counter)
        for p in pairs:
            delta = changed(p)
            for scope in grouping(p):
                tally[scope].update(delta)
                groups[scope].append(p)
            if (any(delta[k] for k in ("new_falls", "new_50", "new_80", "new_100", "wood_changed",
                                       "new_other_hard", "new_jump", "lost_50", "lost_100", "lost_omit"))
                    or (not p.same and p.new.slip_mm > 100)):
                exceptions.append(failure_row(name, p, delta))
        for scope in sorted(tally):
            summary.append(describe(name, scope, tally[scope], groups[scope]))
    return summary, exceptions, sources

def render_report(summary, exceptions):
    rows = {(r["version"], r["scope"]): r for r in summary}
    out = [
        "# A/B 历史开发筛查复评",
        "",
        "按[防跌优先规则](../RULES.md)只读复算。以下为两条路线已完成的历史开发筛查，"
        "不同版本的个体和任务并不完全相同。完整复核需从物理初态配对重跑。"
        "此处没有使用新复评、独立验收或真机结果。",
        "",
        "**后续反例另列。** 主线已报告 N33（B33）与 B37 在 F04b 的转向收步出现新增跌倒。"
        "此结论来自主线通报，未读取该批原始记录。表内零新增只限列出的历史工况，不能据此放行这两个原版。"
        "另见[边界与新构造器](README.md)。",
        "",
        "## 同一程序跨批次合计",
        "",
        "各行只合并源码和 12 项参数一致且工况键不重叠的批次。跌倒按 q09 → 该版，"
        "完整救回要求原已跌倒且该版通过全部原评分。木地列只计原通过样本的 96 列轨迹变化。",
        "",
        "| 版本 | 工况 / 实际重跑 | 全地面跌倒 | 新跌 / 免跌 / 完整救回 | 标准垫跌倒 | 垫上降幅 | 垫上完整救回 | 木地变轨 / 原过 | 其他新硬失败 / 新突变 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for name in CASES:
        r, m = rows[name, "all"], rows[name, "ground/mat"]
        wood = f"{r['wood_changed']}/{r['wood_protected']}" if r["wood_protected"] else "未覆盖"
        out.append(f"| {name} | {r['n']} / {r['reruns']} | {r['base_falls']}→{r['falls']} | "
                   f"{r['new_falls']} / {r['saved']} / {r['full_rescue_50']} | {m['base_falls']}→{m['falls']} | "
                   f"{pct(m)} | {m['full_rescue_50']} | {wood} | {r['new_other_hard']} / {r['new_jump']} |")
    out.extend([
        "",
        "A05 与 A17 的分母只含实际筛中的工况。A05 的 73 个垫上样本恰好覆盖共享集全部 43 次垫上跌倒。"
        "A17 合并 a17 与 a18，仅覆盖两组 97 次垫上跌倒中的 41 次。另 56 次效果未知。"
        "A17 已见 35 次免跌，占两组已知基线垫上跌倒 36.1%。两版均未测原通过木地的保护效果。",
        "",
        "B 系列及 N31/33/36 的原筛查对未发现首次干预的工况复用 q09。"
        "实跑数含个别原拒写复核，木地变轨为沿用筛查逻辑的结果。"
        "同一程序若被不同批次命名，按下表及[来源](sources.csv)追溯。",
        "",
        "## 通过数和滑移",
        "",
        "前三列均为全地面 q09 → 该版。重算时只更改 slide，保留跌倒、支撑、拒写、限位、"
        "时限、停距、方向等所有其他失败。新增超线只计同一工况由原未超过变为超过。",
        "",
        "| 版本 | 原 50 mm | 分级 100 mm | 只移除 slide | 原过丢失 | 该版五档滑移分布 | 新超 50 / 80 / 100 | 新超 50 最大 mm |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ])
    for name in CASES:
        r = rows[name, "all"]
        dist = " / ".join(str(r["code_" + b]) for b in BANDS)
        new = [x["new_mm"] for x in exceptions if x["version"] == name and x["new_50"]]
        mx = f"{max(new):.1f}" if new else "—"
        out.append(f"| {name} | {r['base_pass_50']}→{r['pass_50']} | {r['base_pass_100']}→{r['pass_100']} | "
                   f"{r['base_pass_omit']}→{r['pass_omit']} | {r['lost_50']} | {dist} | "
                   f"{r['new_50']} / {r['new_80']} / {r['new_100']} | {mx} |")
    out.extend([
        "",
        "五档依次为 ≤30、(30,50]、(50,80]、(80,100]、>100 mm。"
        "超过 100 mm 的绝对数量和新增数量分别报告。移除 slide 只用于敏感性复算。"
        "高滑移、未完成动作、未收稳和滑行均需单独复核。",
        "",
        "## 逐批追溯",
        "",
        "| 候选和参数键 | 历史批次 | 工况 / 实跑 | 全地面跌倒 | 新跌 | 标准垫跌倒 | 原通过增 / 损 | 新超 50 / 100 mm |",
        "|---|---|---:|---:|---:|---:|---:|---:|",
    ])
    for name, (actor, labels) in CASES.items():
        for label in labels.split():
            r = rows[name, "batch/" + label]
            m = rows.get((name, "batch/" + label + "/mat"))
            mat = f"{m['base_falls']}→{m['falls']}" if m else "—"
            link = f"../../a/evidence/{label}.json" if label.startswith("a") else f"../../b/evidence/{label}/design.json"
            out.append(f"| {name} · {actor} | [{label}]({link}) | {r['n']} / {r['reruns']} | "
                       f"{r['base_falls']}→{r['falls']} | {r['new_falls']} | {mat} | "
                       f"{r['gained_50']} / {r['lost_50']} | {r['new_50']} / {r['new_100']} |")
    out.extend([
        "",
        "[口径、限制与复算](README.md) · [全部分组](summary.csv) · "
        "[原通过损失、新超线和其他例外](exceptions.csv) · [源码摘要与参数](sources.csv)",
    ])
    return "\n".join(out) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true", help="create missing reports, never overwrite")
    mode = parser.parse_args()
    raw = gzip.decompress(DATA.read_bytes())
    require(sha(raw) == DIGEST, "unexpected snapshot")
    data = json.loads(raw)
    require(tuple(data["fields"]) == FIELDS, "schema")
    summary, exceptions, sources = tables(data)
    outputs = {"REPORT.md": render_report(summary, exceptions), "summary.csv": render_csv(summary),
               "exceptions.csv": render_csv(exceptions), "sources.csv": render_csv(sources)}
    for name, value in outputs.items():
        path = HERE / name
        if mode.write:
            with path.open("xb") as f:
                f.write(value.encode())
        else:
            require(path.read_bytes() == value.encode(), name)
        print(name, sha(value.encode()))


if __name__ == "__main__":
    main()
