"""Brief human-facing results. Decisions come from archived original grades."""
from .inputs import PANELS

LABELS = dict(main="主面板", stresses="压力", forward="前进", reverse="后退",
              reverse_stress="后退压力", rise="坐起")
REASONS = dict(new_fall="新增跌倒", new_hard="新增硬失败", new_jump="新增动作突变",
               wood_changed="木地保护失效", pass_declined="通过数下降", cross_declined="完整穿越下降")


def yes(flag):
    if flag is None:
        return "—"
    return "是" if flag else "否"


def change(g, k):
    return f"{g['base_'+k]}→{g['passed' if k == 'pass' else k]}"


def rate(v):
    return "—" if v is None else f"{v:.2f}%"


def decision(d):
    if d["stage"] == "development":
        return "开发保护满足" if d["protected"] else "开发保护否决"
    if not d["protected"]:
        return "独立保护否决"
    if d["mat"]["goals"]["30"] is None:
        return "独立保护满足，标准垫无基线跌倒"
    return "独立保护满足，主目标达标" if d["mat"]["goals"]["30"] else "独立保护满足，主目标未达"


def concise(d):
    m = d["mat"]
    cells = [d["files"]["main"]["batch"], d["actor"], decision(d), m["n"],
             f"{m['base_fall']}→{m['fall']}", rate(m["reduction_pct"])]
    cells += [yes(m["goals"][str(p)]) for p in (30, 60, 90)]
    return "| " + " | ".join(map(str, cells)) + " |"


def breakdown(d):
    repeated = (f"与先前各套有 {d['repeated_q09']} 个相同工况，q09 的轨迹哈希与关键评分逐条一致。"
                if d['repeated_q09'] else "")
    rows = ["", f"## {d['files']['main']['batch']} · {d['actor']}", "",
            f"候选源码 SHA-256 `{d['controller']}`。"+repeated, "",
            "| 面板 | 对数 | 通过 | 跌倒 | 免跌 / 完整救回 | 新跌 / 新硬失败 / 突变 | 滑移超限（新增） | 木地保护 |",
            "|---|---:|---:|---:|---:|---:|---:|---:|"]
    lines = []
    for k, label in LABELS.items():
        panel = d["panels"][k]
        c = panel["totals"]
        rows.append(f"| {label} | {c['n']} | {change(c, 'pass')} | {change(c,'fall')} | "
                    f"{c['rescued']} / {c['full_rescue']} | {c['new_fall']} / {c['new_hard']} / {c['new_jump']} | "
                    f"{change(c,'slide')}（{c['new_slide']}） | {c['wood_equal']}/{c['wood_eligible']} |")
        for kind in panel["failed_surfaces"]:
            g = panel["surfaces"][kind]
            why = "、".join(v for f, v in REASONS.items() if g[f])
            flags = "、".join(f"{f} ×{n}" for f, n in sorted(g["added_flags"].items()))
            crossing = f"穿越 {change(g,'cross')}，" if g["cross_n"] else ""
            lines.append(f"- {label} `{kind}` 出现{why}。通过 {change(g,'pass')}，"
                         f"{crossing}滑移超限 {change(g,'slide')}。"
                         + (f"新增原因有 {flags}。" if flags else ""))
    rows += [""] + (lines or ["各面板按地面分别核对通过数与穿越数，未发现保护否决。"])
    rows += ["", "| 面板与地面 | 对数 | 完整穿越 | 新增 / 丢失穿越 | 滑移 P95 mm |",
             "|---|---:|---:|---:|---:|"]
    for k, label in LABELS.items():
        for kind, g in sorted(d["panels"][k]["surfaces"].items()):
            if g["cross_n"]:
                rows.append(f"| {label} {kind} | {g['cross_n']} | {change(g,'cross')} | "
                            f"{g['cross_gained']} / {g['cross_lost']} | "
                            f"{g['base_slip95_mm']:.1f}→{g['slip95_mm']:.1f} |")
    refs = d["panels"]["main"]["references"]
    if refs:
        rows += ["", "主面板另与两种 velstand 逐案对照，以下箭头从相应参考指向候选，均不参与保护判定。", ""]
        for ref in ("export", "execution"):
            g = refs[ref]
            rows.append(f"- {ref} 共 {g['n']} 对。通过 {change(g, 'pass')}，跌倒 {change(g, 'fall')}，"
                        f"相对该参考新增跌倒 {g['new_fall']} 例。")
    return rows


def render(data):
    records = data["sets"]
    rows = ["# V2 四组资格证据核对", "",
            "所有比较沿用封存评分。箭头从 q09 指向同套候选。标准垫只统计主面板，每个层级按物理跌倒的相对降幅独立列示。"
            "保护条件优先，标准垫降幅不能抵消其他地面的失败。", "",
            "| 主批次 | 候选 | 判断 | 标准垫对数 | 跌倒 | 降幅 | ≥30% | ≥60% | ≥90% |",
            "|---|---|---|---:|---:|---:|---:|---:|---:|"]
    rows.extend(map(concise, records))
    if data["freeze"]:
        rows += ["", f"唯一冻结候选对应开发证据 `{data['freeze']['nominated']}`。独立结果单列，"
                 "未与开发结果合并。"]
    else:
        rows += ["", "此处仅含开发集。各方案可在同一批机器上比较，不能把重复工况或多套最优值累加为独立验证。"]
    if data["evaluator_variations"]:
        rows += ["", "不同套归档的评测文件指纹存在变化，详见 JSON 的 `evaluator_variations`。"
                 "套内共同文件已核对。跨套差异需结合当时的评测器解释。"]
    for d in records:
        rows.extend(breakdown(d))
    rows += ["", "## 阅读口径", "",
             "- 主面板、压力、前进分别使用 v2.check。回归单独使用 regress.audit，拆出后退、后退压力、坐起。"
             "每个面板内逐地面比较通过数和完整穿越，逐对检查新增硬失败原因、动作突变及木地原通过的 96 列哈希。",
             "- 免跌仅指原跌倒而候选没有跌倒。完整救回另须通过原评分。新硬失败包含新增跌倒，不宜相加。"
             "回归另纳入行走段支撑与滑移异常。滑移超限取既有 slide 或 walk_slide，坐起只看行走窗。P95 包含早停回合。",
             "- [JSON 明细](review.json) 保留每个面板及地面分母、滑移变化、穿越得失、异常工况、封存指纹与保护结论。"
             "检查不运行控制器或重算物理，不能证明真机可靠性。", ""]
    return "\n".join(rows).encode("utf8")


def evaluator_variations(records):
    diff = {}
    for panel in PANELS:
        files = [d["files"][panel]["evaluator"] for d in records]
        changed = [name for name in sorted(set().union(*files)) if len({f.get(name) for f in files}) > 1]
        if changed:
            diff[panel] = changed
    return diff
