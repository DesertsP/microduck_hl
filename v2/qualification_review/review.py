"""Read and reconcile complete, archived score sets. No controller or simulated trajectories."""
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from math import isfinite

from terrain.gate import require
from v2 import check
from v2.regress import audit
from v2.summary.evidence import SUITES, supplemental
from .inputs import PANELS, Q09, digest, header, identity


def levels(c):
    a, b = c["base_fall"], c["fall"]
    return dict(base_fall=a, fall=b, n=c["n"], reduction_pct=100*(a-b)/a if a else None,
                goals={str(p): ((a-b)*100 >= p*a if a else None) for p in (30, 60, 90)})


def signature(r):
    # Compact outcome fingerprint for repeated cases, independent of JSON field order.
    fields = ("trajectory", "ticks", "fall", "success", "hard", "errors", "refused", "audit_hard",
              "cross_complete", "slip_mm", "walk_slip_mm", "surface", "lag", "imu", "drop_coeff",
              "voltage", "first10", "steps", "stop_mm", "total_mass", "weak", "drop_schedule")
    return digest(audit.dump([r.get(k) for k in fields]))


@dataclass
class History:
    programs: dict = field(default_factory=dict)
    observed: dict = field(default_factory=dict)
    completed: set = field(default_factory=set)

    def register(self, b):
        require(self.programs.setdefault(b.actor, b.key) == b.key,
                f"{b.actor}: different C source or gains under one name")
        token = tuple(b.records[s]["design_sha256"] for s in PANELS)
        require(token not in self.completed, "duplicate input set")
        self.completed.add(token)

    def note(self, key, actor, r):
        k = actor, key
        value = signature(r)
        reused = k in self.observed
        require(self.observed.setdefault(k, value) == value, f"same case differs {actor} {key}")
        return reused


@dataclass
class Counts:
    totals: Counter = field(default_factory=Counter)
    causes: Counter = field(default_factory=Counter)
    slip: tuple = field(default_factory=lambda: ([], []))

    def record(self, c, new_flags, old_mm, new_mm):
        self.totals.update(c)
        self.causes.update(new_flags)
        self.slip[0].append(old_mm)
        self.slip[1].append(new_mm)

    def finish(self):
        v = self.totals
        require(v["n"] > 0 and v["base_fall"]+v["new_fall"]-v["rescued"] == v["fall"] and
                v["base_pass"]+v["gained"]-v["lost"] == v["passed"] and
                v["base_slide"]+v["new_slide"]-v["removed_slide"] == v["slide"] and
                v["base_cross"]+v["cross_gained"]-v["cross_lost"] == v["cross"], "transition drift")
        def p95(values):
            x = sorted(values)
            rank = (len(x)-1)*.95
            i = int(rank)
            return x[i] if rank == i else x[i]+(x[i+1]-x[i])*(rank-i)
        return dict(v, added_flags=dict(self.causes), base_slip95_mm=p95(self.slip[0]),
                    slip95_mm=p95(self.slip[1]), pass_declined=v["passed"] < v["base_pass"],
                    cross_declined=v["cross"] < v["base_cross"])


def pair(a, b, regression):
    flags = lambda r: (set(r["hard"]) | set(r["audit_hard"])) if regression else check.flags(r)
    old, cur = flags(a), flags(b)
    added = cur-old
    slide_a = bool(old & {"slide", "walk_slide"})
    slide_b = bool(cur & {"slide", "walk_slide"})
    cross_a, cross_b = (r.get("cross_complete", False) for r in (a, b))
    if a["kind"] in ("enter", "exit"):
        for r in (a, b):
            require(type(r["cross_complete"]) is bool and
                    (not r["cross_complete"] or (r["ordered"] and r["after_steps"] and
                     r["success"] and r["ended_on_target" if regression else "ended_across"])),
                    "inconsistent crossing record")
    if regression:
        q, veto = audit.pair_summary((a, b))
        jump = "walk_jump" in veto
        broken = "wood_changed" in veto
    else:
        q = check.pair(a, b)
        jump, broken = q["new_jump"], q["protected"]
        require(bool(q["new_hard"]) == bool(added), "different hard flag decision")
    eligible = a["kind"] == "wood" and a["success"]
    slip_key = "walk_slip_mm" if regression else "slip_mm"
    old_mm, new_mm = a[slip_key], b[slip_key]
    require(all(isfinite(x) and x >= 0 for x in (old_mm, new_mm)), "invalid slip measurement")
    c = dict(n=1, base_pass=a["success"], passed=b["success"],
             gained=b["success"] and not a["success"], lost=a["success"] and not b["success"],
             base_fall=a["fall"], fall=b["fall"], new_fall=b["fall"] and not a["fall"],
             rescued=a["fall"] and not b["fall"], full_rescue=a["fall"] and b["success"],
             base_hard=bool(old), hard=bool(cur), new_hard=bool(added), new_jump=jump,
             base_slide=slide_a, slide=slide_b, new_slide=slide_b and not slide_a,
             removed_slide=slide_a and not slide_b,
             slide_after_rescue=slide_b and not slide_a and a["fall"] and not b["fall"],
             wood_eligible=eligible, wood_equal=eligible and a["trajectory"] == b["trajectory"],
             wood_changed=broken, changed=a["trajectory"] != b["trajectory"],
             cross_n=a["kind"] in ("enter", "exit"), base_cross=cross_a, cross=cross_b,
             cross_lost=cross_a and not cross_b, cross_gained=cross_b and not cross_a)
    return {k: int(v) for k, v in c.items()}, added, old_mm, new_mm


class Panel:
    def __init__(self, name):
        self.name = name
        self.counts = defaultdict(Counts)
        self.exceptions = []

    def record(self, k, a, b):
        c, flags, old, new = pair(a, b, self.name not in SUITES)
        for kind in ("all", a["kind"]):
            self.counts[kind].record(c, flags, old, new)
        if flags or any(c[f] for f in ("wood_changed", "new_jump", "lost", "cross_lost")):
            self.exceptions.append(dict(case=list(k), new_flags=sorted(flags),
                reasons=[f for f in ("wood_changed", "new_jump", "lost", "cross_lost") if c[f]],
                added_errors=sorted(set(b["errors"])-set(a["errors"]))))

    def result(self):
        stats = {k: group.finish() for k, group in self.counts.items()}
        total = stats.pop("all")
        failed = [k for k, g in stats.items() if any(g[f] for f in (
            "new_fall", "new_hard", "new_jump", "wood_changed", "pass_declined", "cross_declined"))]
        return dict(totals=total, surfaces=stats, failed_surfaces=failed,
                    protected=not failed, exceptions=self.exceptions)


def trial_panel(b, panel, history):
    d, groups, end = check.read(b.paths[panel])
    require(d == b.design[panel] and end == b.end[panel], f"{panel} changed during read")
    official = check.audit(groups, b.actor)
    rows = Panel(panel)
    comparisons = {x: Counter() for x in ("export", "execution") if x in d["variants"]}
    reused = 0
    for k, g in groups.items():
        for name, r in g.items():
            supplemental(r)
            require(all(x in r for x in ("vel_lag", "voltage", "drop_coeff", "refused")), "missing condition")
            if panel != "main":
                require("total_mass" in r and "weak" in r, "missing supplementary conditions")
            hit = history.note((panel, *k), name, r)
            reused += int(name == "code" and hit)
        rows.record(k, g["code"], g[b.actor])
        for name, counts in comparisons.items():
            stats = check.pair(g[name], g[b.actor])
            counts.update({k: stats[k] for k in ("n", "base_pass", "passed", "base_fall", "fall",
                                                 "new_fall", "new_hard", "rescued", "full_rescue")})
    result = rows.result()
    for k in ("n", "base_pass", "passed", "base_fall", "fall", "new_fall", "new_hard", "new_jump",
              "base_cross", "cross", "full_rescue", "rescued", "lost", "gained", "changed"):
        require(result["totals"][k] == official["counts"][k], f"{panel}: audit tally {k}")
    require(result["protected"] == official["protected_gates"], f"{panel}: protection mismatch")
    stamp = dict(batch=d["batch"], sha256=end["sha256"], controller=d["controller"],
                 gate=official["protected_gates"], n=len(groups), version=d["version"],
                 counts=official["counts"], mat_reduction=official["mat_reduction"],
                 regress=official["regress"], cross_regress=official["cross_regress"])
    result.update(q09_repeated_cases=reused, references=comparisons)
    return result, stamp


def regression(b, history):
    p = b.paths["regress"]
    summary = audit.verify(p)
    d = b.design["regress"]
    panels = {s: Panel(s) for s in ("reverse", "reverse_stress", "rise")}
    reused = Counter()
    for _, k, (a, c), sha in audit.records(p, d):
        reused[k[0]] += int(history.note(tuple(k), "code", a))
        history.note(tuple(k), b.actor, c)
        panels[k[0]].record(k, a, c)
    require(sha.hexdigest() == b.end["regress"]["sha256"], "regression stream changed")
    result = {}
    for s, panel in panels.items():
        out = panel.result()
        out.update(q09_repeated_cases=reused[s])
        for kind, g in out["surfaces"].items():
            grp = summary["groups"][f"section/{s}/{kind}"]
            for metric, original in (("n", "pairs"), ("passed", "pass"), ("base_pass", "base_pass"),
                                     ("base_fall", "base_fall"), ("fall", "fall"), ("new_fall", "new_fall"),
                                     ("wood_eligible", "protected"), ("wood_equal", "protected_equal"),
                                     ("cross", "cross_complete"), ("base_cross", "base_cross_complete")):
                require(g[metric] == grp[original], f"regression count {s}/{kind}/{metric}")
        result[s] = out
    require(all(g["protected"] for g in result.values()) == summary["pass_regression"],
            "regression protection mismatch")
    stamp = dict(batch=d["batch"], sha256=b.end["regress"]["sha256"], controller=d["controller"],
                 gate=summary["pass_regression"], version=d["version"], counts=summary["totals"])
    return result, stamp


def compute(b, history):
    history.register(b)
    scores, stamps = {}, {}
    for panel in SUITES:
        scores[panel], stamps[panel] = trial_panel(b, panel, history)
    extra, stamps["regress"] = regression(b, history)
    scores.update(extra)
    for name in PANELS:
        d, end, _ = header(b.paths[name])
        require(d == b.design[name] and end == b.end[name], "metadata changed")
    mat = levels(scores["main"]["surfaces"]["mat"])
    protected = all(g["protected"] for g in scores.values())
    return dict(stage=b.stage, start=b.start, actor=b.actor, controller=b.key[1], knobs=list(b.key[2]),
                platform=b.design["main"]["platform"], q09=Q09, model=b.design["main"]["velstand"],
                files=b.records, nomination=stamps, panels=scores, protected=protected, mat=mat)


def link_freeze(development, frozen):
    """Bind the nominated package to the specific evidence that justified freezing it."""
    actor, sha, gains = identity(frozen["actor"], frozen["source"], frozen["knobs"])
    matches = []
    for d in development:
        if (d["actor"], d["controller"], tuple(d["knobs"])) != (actor, sha, gains):
            continue
        for panel, rec in d["nomination"].items():
            stamp = frozen["development"][panel]
            if not all(k in stamp and stamp[k] == x for k, x in rec.items()):
                break
        else:
            matches.append(d)
    require(len(matches) == 1 and matches[0]["protected"] and
            (matches[0]["mat"]["reduction_pct"] or 0) > 0, "missing or inconsistent nomination evidence")
    return matches[0]["files"]["main"]["batch"]
