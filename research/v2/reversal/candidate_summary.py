"""Paired descriptive tables for the q09 reversal extension. No policy execution."""
from collections import Counter, defaultdict

import numpy as np

from v2 import check
from .diagnose import FIELDS, detail, encoded, require, table

ARMS = ("native14", "native30", "low", "sag", "both", "median3", "hold")
NAMES = dict(native14="原供电 0.14", native30="原供电 0.30", low="低压", sag="强压降",
             both="低压与强压降叠加", median3="逐轴三点中值", hold="t250 漏读", all="合计")
TRANSITIONS = ("success", "fall", "pre_fall", "stop_fall", "pre10_then_fall", "late10_fall",
               "sensor_front", "sensor_reverse", "truth_reverse", "steady", "reverse_steady",
               "late10_steady", "refused", "slide", "brake", "drops")
ACTOR_FIELDS = (*TRANSITIONS, "ticks", "trajectory", "prefix250", "hard", "errors", "first10", "fail_t",
                "sensor_front_t", "sensor_rear_t", "sensor_before10", "truth_rear_t", "early_samples",
                "late_samples", "stop_applied", "tilt", "slip_mm", "stop_mm", "power_proxy", "over_ticks",
                "voltage_mean", "clamped", "substeps", "jump", "vx_err", "dx", "trigger", "first_trigger")


def arm(r):
    if r["hold"]:
        return "hold"
    if r["median3"]:
        return "median3"
    return "native" + r["task"][-2:] if r["supply"] == "native" else r["supply"]


def observed(record):
    r, block = record
    d = detail(r, block)
    d.update(slide="slide" in r["hard"], brake="brake" in r["errors"])
    return {key: d[key] if key in d else r[key] for key in ACTOR_FIELDS}


def pair(old, new):
    a, b = old[0], new[0]
    counts = check.pair(a, b)
    row = {key: a[key] for key in (*FIELDS, "family")}
    row.update(arm=arm(a), actor=b["actor"], eligible=int(a["kind"] == "wood" and a["success"]),
               identical=int(a["trajectory"] == b["trajectory"]),
               same_prefix=int(a["prefix250"] == b["prefix250"]),
               added_flags=" ".join(sorted(check.flags(b)-check.flags(a))),
               added_errors=" ".join(sorted(set(b["errors"])-set(a["errors"]))),
               **{k: counts[k] for k in ("protected", "rescued", "full_rescue", "new_fall", "new_hard",
                                         "new_jump", "lost", "gained", "active", "on_success")})
    for prefix, record in (("old_", old), ("", new)):
        row.update({prefix+field: v for field, v in observed(record).items()})
    comparable = row["old_stop_mm"] is not None and row["stop_mm"] is not None
    row["stop_delta_mm"] = row["stop_mm"]-row["old_stop_mm"] if comparable else None
    row["reverse_to_success"] = bool(row["old_sensor_reverse"] and row["success"])
    row["fall_reverse_to_success"] = bool(row["old_sensor_reverse"] and row["old_fall"] and row["success"])
    row["fall_reverse_avoided"] = bool(row["old_sensor_reverse"] and row["rescued"])
    row["reverse_new_fall"] = bool(row["sensor_reverse"] and row["new_fall"])
    return row


def percentile(x, p):
    return float(np.percentile(x, p)) if x else None


def measures(rows):
    out = dict(n=len(rows), machines=len({r["seed"] for r in rows}))
    for key in ("eligible", "protected", "identical", "same_prefix", "new_hard", "new_jump",
                "rescued", "full_rescue", "lost", "gained", "active", "on_success",
                "reverse_to_success", "fall_reverse_to_success", "fall_reverse_avoided", "reverse_new_fall"):
        out[key] = sum(r[key] for r in rows)
    out["wood_preserved"] = out["eligible"]-out["protected"]
    reasons = Counter(f for r in rows for f in r["added_flags"].split())
    out["new_hard_reasons"] = " ".join(f"{f}={reasons[f]}" for f in sorted(reasons))
    out["active_at_stop_or_later"] = sum(r["active"] and r["first_trigger"] >= 250 for r in rows)
    out["active_wood_pass"] = sum(r["eligible"] and r["active"] for r in rows)
    for flag in TRANSITIONS:
        a = [bool(r["old_"+flag]) for r in rows]
        b = [bool(r[flag]) for r in rows]
        out["old_"+flag] = sum(a)
        out[flag] = sum(b)
        out["new_"+flag] = sum(v and not u for u, v in zip(a, b))
        out["removed_"+flag] = sum(u and not v for u, v in zip(a, b))
    for prefix in ("old_", ""):
        out[prefix+"early_seen"] = sum(r[prefix+"early_samples"] > 0 for r in rows)
        out[prefix+"late_seen"] = sum(r[prefix+"late_samples"] > 0 for r in rows)
        out[prefix+"reverse_fall"] = sum(r[prefix+"sensor_reverse"] and r[prefix+"fall"] for r in rows)
        out[prefix+"reverse_late10_fall"] = sum(r[prefix+"sensor_reverse"] and r[prefix+"late10_fall"] for r in rows)
        out[prefix+"front_success"] = sum(r[prefix+"sensor_front"] and r[prefix+"success"] for r in rows)
        out[prefix+"clamped_pct"] = 100 * sum(r[prefix+"clamped"] for r in rows) / sum(
            r[prefix+"substeps"] for r in rows)
        out[prefix+"stop_seen"] = sum(r[prefix+"stop_mm"] is not None for r in rows)
        for field in ("slip_mm", "tilt", "power_proxy", "vx_err", "dx", "jump"):
            values = [r[prefix+field] for r in rows if r[prefix+field] is not None]
            out[prefix+field+"_p95"] = percentile(values, 95)
    stops = [r for r in rows if r["stop_delta_mm"] is not None]
    out["paired_stops"] = len(stops)
    out["stop_longer"] = sum(r["stop_delta_mm"] > 0 for r in stops)
    for col in ("old_stop_mm", "stop_mm", "stop_delta_mm"):
        for p in (50, 95):
            out[f"{col}_p{p}"] = percentile([r[col] for r in stops], p)
    require(out["removed_fall"] == out["rescued"] and out["removed_success"] == out["lost"],
            "inconsistent paired transitions")
    return out


def groups(rows):
    indexed = defaultdict(list)
    for r in rows:
        a, k, f, i, e = r["arm"], r["kind"], r["family"], r["imu"], r["lag"]
        for group in (("all", "all", "all", "", ""), (a, "all", "all", "", ""),
                      ("all", k, "all", "", ""), (a, k, "all", "", ""),
                      ("all", "all", f, "", ""), (a, "all", f, "", ""),
                      (a, "all", "all", i, e), (a, k, "all", i, e)):
            indexed[group].append(r)
    for (a, k, f, i, e), members in indexed.items():
        yield dict(arm=a, kind=k, family=f, imu=i, lag=e, **measures(members))


def number(x):
    return "—" if x is None else f"{x:.1f}"


def dashboard(actor, summary, audit):
    def get(a, k="all"):
        return next(z for z in summary if z["arm"] == a and z["kind"] == k and
                    z["family"] == "all" and z["imu"] == "")
    def two(g, key):
        return f"{g['old_'+key]}→{g[key]}"
    def stop(g, p):
        k = "stop_mm_p"+str(p)
        return number(g["old_"+k])+"→"+number(g[k])
    overall = get("all")
    wood = get("all", "wood")
    conditions = [get(a) for a in (*ARMS, "all")]
    base = "通过" if audit["protected_gates"] else "未通过"
    parts = [
        f"# q09 与 {actor} 的扩域收步诊断", "",
        f"扩域样本保护检查**{base}**。木地原通过轨迹的 96 列哈希一致 "
        f"{wood['wood_preserved']}/{wood['eligible']}。全组新增跌倒 {overall['new_fall']} 对，"
        f"新增硬失败 {overall['new_hard']} 对，新增动作突变 {overall['new_jump']} 对。"
        f"原跌倒中 {overall['rescued']} 对免跌，{overall['full_rescue']} 对恢复原评分通过。", "",
        "箭头从 q09 指向候选。16 台开发机器反复在三类地面及多个压力条件下测试。"
        "合计只描述本批，不能作为独立试次、正式留出或真机结论。", "",
        "| 开发条件 | 对数 | 通过 | 跌倒 | 新跌 | 新硬失败 | 免跌 / 完整救回 | 原通过转失败 | 木地保护 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for g in conditions:
        parts.append(f"| {NAMES[g['arm']]} | {g['n']} | {two(g,'success')} | {two(g,'fall')} | "
                     f"{g['new_fall']} | {g['new_hard']} | {g['rescued']} / {g['full_rescue']} | "
                     f"{g['lost']} | {g['wood_preserved']}/{g['eligible']} |")
    parts.extend(["", "新硬失败按每对新增的原因计数，包含新增跌倒和拒写，一对最多记一次。"
                  "新增突变独立检查。总体保护沿用 v2.check，各地面通过总数不可下降。",
                  f"逐原因统计为 {overall['new_hard_reasons'] or '无新增'}。同一对可能同时出现多项。"
                  f"候选在 {overall['active']} 个回合记录了介入，其中 {overall['active_at_stop_or_later']} "
                  f"例首次介入在 t250 及之后。原通过木地样本出现介入 {wood['active_wood_pass']} 例。", "",
                  "| 地面 | 对数 | 通过 | 跌倒 | 新硬失败 | 新突变 | 滑移超限 | 停距超限 |",
                  "|---|---:|---:|---:|---:|---:|---:|---:|"])
    for k in ("wood", "mat", "patch"):
        g = get("all", k)
        parts.append(f"| {k} | {g['n']} | {two(g,'success')} | {two(g,'fall')} | {g['new_hard']} | "
                     f"{g['new_jump']} | {two(g,'slide')} | {two(g,'brake')} |")
    parts.extend(["", "## 停令后时序和停距", "",
                  "| 开发条件 | 停后跌倒 | 停后首次达 10° 再跌 | 反摆 | 反摆并跌 | 原反摆跌倒中免跌 / 完整救回 | 可比停距 | 中位 mm | P95 mm |",
                  "|---|---:|---:|---:|---:|---:|---:|---:|---:|"])
    for g in conditions:
        parts.append(f"| {NAMES[g['arm']]} | {two(g,'stop_fall')} | {two(g,'late10_fall')} | "
                     f"{two(g,'sensor_reverse')} | {two(g,'reverse_fall')} | "
                     f"{g['fall_reverse_avoided']} / {g['fall_reverse_to_success']} | "
                     f"{g['paired_stops']}/{g['n']} | {stop(g,50)} | {stop(g,95)} |")
    parts.extend(["",
        "停令为 t250。反摆需在 t250–269 观测到俯仰 ≥4°，t270 起观测到 ≤−8°。10° 指真值总倾角。"
        "提前终止会截断反摆观察机会。停距只比较双方都有原评分停距的配对，未抵消任何失败。", "",
        "除了原供电 0.30，其他组均请求 0.14 m/s。低压、强压降、三点中值与漏读均为合成压力。"
        "三点中值不叠加 IMU 延迟。漏读组保留 t250 前终止、实际尚未漏读的样本。", "",
        f"全组实际漏读 {two(overall,'drops')} 次，能观察到 t270 及以后的回合 "
        f"{two(overall,'late_seen')}，原评分通过且出现早期前倾 {two(overall,'front_success')}。"
        f"自行收稳 {two(overall,'steady')}。自行收稳沿用附加诊断定义，不改变原评分。", "",
        "[逐对数据](pairs.csv) · [分地面、时序与机器族](strata.csv) · "
        "[保护检查和例外](audit.json) · [输入指纹](design.json) · [完整性清单](complete.json)", ""])
    return "\n".join(parts).encode("utf8")


def products(actor, base, paired, audit):
    require(list(base) == list(paired) and len(base) == 1152, "unmatched grid")
    rows = [pair(base[k], paired[k]) for k in base]
    summary = list(groups(rows))
    quick = [s for s in summary if s["family"] == "all" and s["imu"] == ""]
    totals = next(z for z in quick if z["kind"] == z["arm"] == "all")
    require(totals["n"] == 1152 and totals["machines"] == 16 and totals["eligible"] == 384,
            "incomplete wood grid")
    for key in ("n", "fall", "new_fall", "new_hard", "protected", "new_jump", "full_rescue", "lost"):
        require(totals[key] == audit["counts"][key], f"independent tally mismatch {key}")
    flags = Counter(f for r in rows for f in r["added_flags"].split())
    for name, count in flags.items():
        require(count == audit["counts"]["new_"+name+"_flag"], f"flag mismatch {name}")
    return {"pairs.csv": table(rows), "strata.csv": table(summary), "summary.csv": table(quick),
            "audit.json": encoded(audit), "REPORT.md": dashboard(actor, summary, audit)}
