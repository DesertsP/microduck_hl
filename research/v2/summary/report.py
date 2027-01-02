"""Chinese report. All table rows derive from the same explicit actor."""

from .aggregate import CATEGORIES, DRAWS
from .evidence import KINDS, REFS, TASKS

LABELS = {
    "code": "q09", "export": "导出", "execution": "执行", "main": "主面板",
    "stresses": "压力", "forward": "前进回归", "wood": "木地代理", "mat": "标准垫",
    "patch": "不均垫", "split": "左右异质", "splitR": "异质镜像", "enter": "硬转软",
    "exit": "软转硬", "firm": "较硬垫", "deep": "较软垫", "shear": "剪切变化",
    "slick": "低摩擦硬地", "short14": "0.14 直行", "short20": "0.20 直行",
    "short30": "0.30 直行", "turnL": "减速左转", "turnR": "减速右转",
    "stickL": "连续手柄左", "stickR": "连续手柄右", "long16": "10 m × 0.16",
    "long20": "10 m × 0.20", "stand": "10 分钟站立", "cycle": "50 次起停",
    "base": "无额外压力", "bus": "丢帧", "zero": "双踝零偏", "combo": "丢帧＋零偏",
    "left": "左腿衰减", "right": "右腿衰减", "mass": "配重", "all": "组合压力",
}
AXES = ("suite", "base", "axis", "kind", "task", "family", "stress")


def stage(a, b):
    if not a:
        return "基线零跌，仅报计数"
    for pct, name in ((90, "突破"), (60, "优秀"), (30, "达标")):
        if (a - b) * 100 >= a * pct:
            return name
    return "未达 30%"


def num(x, digits=1):
    return "—" if x is None else f"{x:.{digits}f}"


def ci(row, key):
    if row[key] is None:
        return "—"
    point = num(row[key], 2)
    if row[key + "_lo"] is None:
        return point
    return f"{point} [{num(row[key + '_lo'], 2)}, {num(row[key + '_hi'], 2)}]"


def cells(*args):
    return "| " + " | ".join(map(str, args)) + " |"


def header(*args):
    return [cells(*args), cells(*(["---"] * len(args)))]


def change(row, before, after=None):
    return f"{row[before if after else 'base_' + before]}→{row[after or before]}"


def weakest(groups, field, rank):
    target = rank(g[field] / g["n"] for g in groups)
    where = [g for g in groups if g[field] / g["n"] == target]
    if not target and rank is max:
        return "各族 0"
    return "、".join(f"F{g['family']} {g[field]}/{g['n']}" for g in where)


def ident(row):
    return tuple(row[k] for k in AXES)


def key(suite="main", base="code", axis="all", kind="", task="", family="", stress=""):
    return suite, base, axis, kind, task, family, stress


def report(tables, meta):
    groups = {ident(g): g for g in tables.groups}
    intervals = {ident(g): g for g in tables.intervals}
    tails = {(ident(g), g["metric"]): g for g in tables.tails}
    suites = tuple(meta["inputs"])
    refs = [b for b in REFS if key(base=b) in groups]
    profiles = [(LABELS[b], b, "base_") for b in refs] + [("候选", "code", "")]
    mat = key(axis="kind", kind="mat")
    a = groups[mat]
    i = intervals[mat]
    full = len(suites) == 3
    dev = meta["stage"] != "frozen"
    label = "开发数据" if dev else "冻结后独立数据"
    protected = all(item["protected_gates"] for item in tables.gates.values())
    verdict = "所列面板保护项满足" if protected else "所列面板存在保护否决项"
    tag = stage(a["base_fall"], a["fall"])
    delta = f"跌倒降幅 {ci(i, 'reduction_pct')}%，单项{tag}。" if a["base_fall"] else "基线零跌，仅报告计数。"
    rollouts = sum(g["cases"] * (2 + 2 * int("export" in g["actors"])) for g in meta["inputs"].values())
    out = [
        f"# V2 稳定性配对复算 · {label}",
        "",
        f"候选 `{meta['actor']}`，C 源码 SHA-256 `{meta['controller']}`。",
        "",
        f"**标准垫 {a['n']} 对，q09 {a['base_fall']} 跌，候选 {a['fall']} 跌。** "
        f"{delta}原跌倒中 {a['rescued']} 例免跌，其中 {a['full_rescue']} 例完整通过。"
        f"新增跌倒 {a['new_fall']} 例，新增硬失败 {a['new_hard']} 例。**{verdict}。**",
        "",
        f"所列版本共 {rollouts:,} 个仿真回合。后退和坐起另计，不能据此批准上机。"
        + ("开发数据可参与选优，不构成独立验收。" if dev else "同一冻结候选贯穿三个面板。")
        + ("" if full else "本次未提供压力与前进回归。"),
        "",
        *header("分组", "批次", "整机数", "每版回合", "对照", "新增跌 / 硬失败 / 突变", "通过下降地面", "穿越下降地面"),
    ]
    for s, batch in meta["inputs"].items():
        row, audit = groups[key(s)], tables.gates[s]
        out.append(cells(LABELS[s], batch["batch"], row["machines"], row["n"],
                         "、".join(LABELS[b] for b in refs) if s == "main" else "q09",
                         f"{row['new_fall']} / {row['new_hard']} / {row['new_jump']}",
                         "、".join(audit["regress"]) or "无", "、".join(audit["cross_regress"]) or "无"))
    out += ["", "## 主面板", "",
            "各栏依次为完整通过、物理跌倒、有硬失败的回合数。分地面和分指令重复切分同一批样本。"
            + ("导出与执行均为 velstand，倍率 1，头腿滤波系数分别为 1/1 与 0.5/0.7。"
               if len(refs) > 1 else "开发批次未提供 velstand。"),
            "", *header("条件", "每版", *(p[0] for p in profiles), "相对 q09 新跌 / 新硬失败")]
    for name, axis, kind, task in ([("整体", "all", "", "")] +
                                    [(LABELS[k], "kind", k, "") for k in KINDS] +
                                    [(LABELS[t], "task", "", t) for t in TASKS]):
        fields = []
        for _, b, prefix in profiles:
            g = groups[key("main", b, axis, kind, task)]
            fields.append(" / ".join(map(str, [g["base_pass" if prefix else "passed"],
                                                g[prefix+"fall"], g[prefix+"hard"]])))
        out.append(cells(name, g["n"], *fields, f"{g['new_fall']} / {g['new_hard']}"))

    out += ["", "### 主面板各版本的硬失败与交接", "",
            "原评分保留请求越界（limit）。低通过率可能同时受限位请求、任务效果和稳定性影响。"
            "同例可有多个原因。穿越数以该方向所有回合为分母。", "",
            *header("版本", "硬失败原因与计数", "请求越界帧", "硬转软完成", "软转硬完成")]
    for name, b, prefix in profiles:
        reasons = [r for r in tables.reasons if r["suite"] == "main" and r["axis"] == "all" and
                   r["base"] == b and r["category"] == "hard"]
        field = "base_n" if prefix else "candidate_n"
        reason_text = "、".join(f"{r['flag']} {r[field]}" for r in reasons if r[field]) or "无"
        cross = [groups[key(base=b, axis="kind", kind=k)] for k in ("enter", "exit")]
        out.append(cells(name, reason_text, groups[key(base=b)][prefix+"limit_frames"],
                         *(f"{g[prefix+'cross']}/{g['n']}" for g in cross)))

    out += ["", "### 标准垫配对变化与不确定性", "",
            *header("对照", "免跌 / 完整救回", "新增跌 / 新硬失败", "新增通过 / 丢失通过",
                    "跌倒降幅 %", "新增跌率 %", "新增硬失败率 %")]
    for b in refs:
        k = key(base=b, axis="kind", kind="mat")
        g, it = groups[k], intervals[k]
        out.append(cells(LABELS[b], f"{g['rescued']} / {g['full_rescue']}",
                         f"{g['new_fall']} / {g['new_hard']}", f"{g['gained']} / {g['lost']}",
                         ci(it, "reduction_pct"), ci(it, "new_fall_pct"), ci(it, "new_hard_pct")))
    out += ["",
            f"方括号为 95% 区间，按整台虚拟机器配对重采样 {DRAWS:,} 次，取第 2.5 和 97.5 百分位。"
            f"q09 降幅有 {i['positive_base_draws']:,} 次分母非零。基线零跌不计算相对降幅。"
            "新增率以全部配对回合为分母。组内观测零事件时重采样区间会退化到零，不能证明真实风险为零。"
            "只用 q09 决定保护条件及标准垫层级，NN 差值仅作对照。",
            "",
            "### 最弱机器族", "",
            "按个体编号除以 4 的余数分族，保留并列结果。分母为族内回合数。", "",
            *header("范围", "版本", "最低通过率对应族与计数", "最高跌倒率对应族与计数")]
    for s, kind in [("main", ""), ("main", "mat"), *((s, "") for s in suites[1:])]:
        for name, b, prefix in (profiles if s == "main" else (profiles[0], profiles[-1])):
            rows = [g for g in tables.groups if g["suite"] == s and g["base"] == b and g["kind"] == kind
                    and g["axis"] == ("kind_family" if kind else "family")]
            out.append(cells(LABELS[kind or s], name, weakest(rows, "base_pass" if prefix else "passed", min),
                             weakest(rows, prefix + "fall", max)))

    out += ["", "### 标准垫运动代价与尾部", "",
            "各数值为回合分布的 P95。停距列括号内为有原评分停距的样本数。"
            "跟踪误差来自已观测的 0.4 秒运动窗口。停距和跟踪误差受提前终止影响。"
            "负载为执行帧力矩平方和的回合均值，不能换算成能耗。", "",
            *header("版本", "倾角 °", "滑移 mm", "停距 mm", "纵向 RMS m/s", "横向 RMS m/s", "转向 RMS rad/s", "负载代理")]
    for name, b, prefix in profiles:
        rowkey = key(base=b, axis="kind", kind="mat")
        values = []
        for j, field in enumerate(("tilt_deg", "slip_mm", "stop_mm", "vx_rms_mps", "vy_rms_mps",
                                   "turn_rms_rps", "load_proxy")):
            stat = tails.get((rowkey, field), {})
            side = prefix or "candidate_"
            value = num(stat.get(side+"p95"), 1 if j < 3 else 3)
            if field == "stop_mm":
                value += f" ({stat.get(side+'n', 0)})"
            values.append(value)
        out.append(cells(name, *values))

    out += ["", "## 保护与交接", "",
            "以下箭头均为 q09 → 候选。木地只允许修改原失败回合，原通过逐对核对完整 96 列轨迹哈希。"
            "触发按候选报告的干预帧数大于零识别，在原通过回合上触发只作为误触发线索。", "",
            *header("分组", "木地原通过", "其中触发", "原通过哈希改变", "原通过丢失", "原失败修好",
                    "全地触发 / 原通过中触发", "越界帧", "拒写回合", "候选微小超幅 / 明显超幅")]
    for s in suites:
        g = groups[key(s)]
        out.append(cells(LABELS[s], g["wood_pass"], g["wood_on_success"], g["protected"], g["wood_lost"], g["wood_fixed"],
                         f"{g['active']} / {g['on_success']}", change(g, "limit_frames"), change(g, "refused"),
                         f"{g['over039'] - g['over_margin']} / {g['over_margin']}"))
    out += ["", "微小超幅指单回合最大关节指令变化在 (0.39, 0.3900002] rad，单列浮点舍入量级。"
            "明显超幅指超过该范围。新增突变沿用 v2.check 的逐对比较。新增硬失败按原因集合之差计回合，"
            "原有其他失败也不豁免。拒写与 invalid 可出现在同一例，原因不可相加。", "",
            *header("分组", "候选各硬失败原因及回合数", "相对 q09 新增原因及回合数", "完整通过增 / 失")]
    for s in suites:
        reasons = [r for r in tables.reasons if r["suite"] == s and r["axis"] == "all" and
                   r["base"] == "code" and r["category"] == "hard"]
        g = groups[key(s)]
        counts = ["、".join(f"{r['flag']} {r[f]}" for r in reasons if r[f]) or "无"
                  for f in ("candidate_n", "added_n")]
        out.append(cells(LABELS[s], *counts, f"{g['gained']} / {g['lost']}"))
    out += ["",
            "穿越按首个未满足条件互斥分类，未过界仍计入原分母。依次检查先后承重、到达后有效换脚、"
            "末帧仅目标面承重及原评分完整通过。", "",
            *header("分组", "方向", "每版", "原通过", "无序或未到", "未换脚", "末端未跨完", "原评分未过", "完整穿越")]
    for s in suites:
        for kind in ("enter", "exit"):
            g = groups[key(s, axis="kind", kind=kind)]
            out.append(cells(LABELS[s], LABELS[kind], g["n"], change(g, "base_pass", "passed"),
                             *(change(g, "class_" + category) for category in CATEGORIES)))

    if full:
        out += ["", "## 压力与前进回归", "",
                "两组均未跑 NN。压力标签与地面切分相互重叠，压力幅度为合成假设。"
                "其他条件下的收益不能抵消新增硬失败。", "",
                *header("分组", "条件", "每版", "通过", "跌倒", "免跌 / 完整救回", "新跌 / 新硬失败")]
        for s, axis in (("stresses", "stress"), ("stresses", "kind"), ("forward", "task")):
            for g in tables.groups:
                if g["suite"] != s or g["axis"] != axis:
                    continue
                out.append(cells(LABELS[s], LABELS[g[axis]], g["n"], change(g, "base_pass", "passed"),
                                 change(g, "fall"), f"{g['rescued']} / {g['full_rescue']}",
                                 f"{g['new_fall']} / {g['new_hard']}"))
        out += ["", "### 10 m 两档", "",
                "到达列要求通过原距离与时限检查且记录完整停段。单独横偏满足数包括未走完的回合。"
                "正式与进阶均保留其余评分条件。正式最大绝对横偏 ≤0.50 m，进阶 ≤0.30 m。", "",
                *header("速度", "地面", "每版", "到达", "仅横偏满足 50 cm", "仅横偏满足 30 cm",
                        "正式通过", "进阶通过")]
        for task in ("long16", "long20"):
            for kind in ("", "wood", "mat", "enter", "exit"):
                g = groups[key("forward", axis="kind_task" if kind else "task", kind=kind, task=task)]
                out.append(cells(task[-2:] + " cm/s", LABELS.get(kind, "合计"), g["n"],
                                 *(change(g, f) for f in ("arrival_window", "lateral50", "lateral30", "formal50", "advanced30"))))
        stand = groups[key("forward", axis="task", task="stand")]
        cycle = groups[key("forward", axis="task", task="cycle")]
        out += ["", f"**连续 50 次起停** 共 {cycle['n']} 对。记录满 50 个周期 {change(cycle, 'full50')}，"
                f"完整通过 {change(cycle, 'base_pass', 'passed')}，"
                f"最大停距超 50 mm 的回合 {change(cycle, 'failed_brake')}，"
                f"回合内 P95 超 30 mm 的回合 {change(cycle, 'failed_p95')}。未完成周期另见逐例表。",
                "", f"**10 分钟受扰站立** 共 {stand['n']} 对。满时长 {change(stand, 'full600')}，"
                f"完整通过 {change(stand, 'base_pass', 'passed')}，"
                f"峰值姿态、基座漂移、扰动恢复未达标分别为 {change(stand, 'failed_peak')}、"
                f"{change(stand, 'failed_drift')}、{change(stand, 'failed_recovery')}。"
                "保留原连续承重滑移评分，未从机身位移推算两足净偏移。"]
    out += ["", "## 复核入口", "",
            "[分层计数](groups.csv) · [失败原因](reasons.csv) · [配对区间](intervals.csv) · "
            "[尾部与变化](tails.csv.gz) · [逐对回合](cases.csv.gz) · [校验清单](manifest.json)"
            + (" · [10 m、循环、长站逐例](special.csv)" if full else ""),
            "",
            "整机与分项结果有重复，不能把各行分母相加。完整救回要求原跌倒且候选原评分通过，"
            "穿越条件另列。分母含全部已登记回合，缺失的连续量不补零。", ""]
    return "\n".join(out)
