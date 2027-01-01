"""Same-case contrasts. Only q09 comparisons enter protocol gates."""

from collections import Counter, defaultdict
from dataclasses import dataclass, field
from functools import lru_cache
from math import fsum

import numpy as np

from v2 import check
from .evidence import REFS

DRAWS = 5000
SEED = 920477
NAMES = ("n", "base_pass", "passed", "lost", "gained", "base_fall", "fall", "rescued",
         "full_rescue", "new_fall", "base_hard", "hard", "new_hard", "new_jump",
         "changed", "protected", "active", "on_success", "base_cross", "cross")
CATEGORIES = ("not_ordered", "no_switch", "wrong_end", "grade_failed", "complete")


def transition(r):
    """Mutually exclusive first missing condition for the supplementary grade."""
    if r["kind"] not in ("enter", "exit"):
        return ""
    if not r["ordered"]:
        return "not_ordered"
    if not r["after_steps"]:
        return "no_switch"
    if not r["ended_across"]:
        return "wrong_end"
    return "complete" if r["success"] else "grade_failed"


def features(r):
    t = r["task"]
    d = {
        "refused": r["refused"], "tilt10": r["first10"] is not None,
        "over039": r["jump"] > .39, "over_margin": r["jump"] > .3900002,
        "settled": r["settled"], "drop_episodes": r["drops"] > 0,
        "limit_frames": r["over_ticks"], "with_stop": r["stop_mm"] is not None,
    }
    if t.startswith("long"):
        d.update(long_n=1, arrival_window="distance" not in r["errors"], formal50=r["success"],
                 advanced30=r["advanced30"], lateral50=r["peak_y"] <= .50, lateral30=r["peak_y"] <= .30)
    if t == "cycle":
        d.update(cycle_n=1, cycles=r["completed_cycles"], full50=r["completed_cycles"] == 50,
                 failed_p95="p95" in r["errors"], failed_brake="brake" in r["errors"])
    if t == "stand":
        d.update(stand_n=1, full600=r["ticks"] == 30000, failed_peak="peak" in r["errors"],
                 failed_drift="drift" in r["errors"], failed_recovery="recovery" in r["errors"])
    if t.startswith("short"):
        d.update(short_n=1, full_short=r["ticks"] == 350)
    if (category := transition(r)):
        d.update(transition_n=1, ordered=r["ordered"], after_switch=r["after_steps"] > 0,
                 ended_across=r["ended_across"])
        d["class_" + category] = 1
    return d


def measures(r):
    """Frame windows, quantities and units in README. Missing values stay missing."""
    t = r["task"]
    speed = r["dx"] / 4 if t.startswith("short") and r["ticks"] == 350 else None
    return {
        "tilt_deg": r["tilt"], "slip_mm": r["slip_mm"], "stop_mm": r["stop_mm"],
        "load_proxy": r["power_proxy"], "vx_rms_mps": r["vx_err"],
        "vy_rms_mps": r["vy_err"], "turn_rms_rps": r["turn_err"],
        "jump_rad": r["jump"], "excess_rad": r["excess"], "over_ticks": r["over_ticks"],
        "onset_s": r["onset"], "elapsed_s": r["elapsed"], "steps": r["steps"],
        "short_v_mps": speed,
        "short_attainment_pct": speed * 10000 / int(t[-2:]) if speed is not None else None,
        "peak_y_m": r["peak_y"] if t.startswith(("short", "long")) else None,
        "yaw95_deg": r.get("yaw95") if t.startswith(("short", "long")) else None,
        "end_drift_mm": r["drift_mm"] if t.startswith(("short", "long")) else None,
        "stand_net_mm": r["gross_m"] * 1000 if t == "stand" else None,
        "cycle_brake95_mm": r.get("brake95_mm"),
    }


@dataclass
class Pair:
    a: dict
    b: dict

    def __post_init__(self):
        a, b = self.a, self.b
        self.counts = check.pair(a, b)
        self.counts["new_tilt10"] = a["first10"] is None and b["first10"] is not None
        self.counts["wood_pass"] = a["kind"] == "wood" and a["success"]
        self.counts["wood_changed_pass"] = self.counts["wood_pass"] and self.counts["changed"]
        self.counts["wood_on_success"] = self.counts["wood_pass"] and self.counts["active"]
        self.counts["wood_lost"] = self.counts["wood_pass"] and not b["success"]
        self.counts["wood_changed_failure"] = a["kind"] == "wood" and not a["success"] and self.counts["changed"]
        self.counts["wood_fixed"] = a["kind"] == "wood" and self.counts["gained"]
        self.counts["cross_lost"] = a.get("cross_complete", False) and not b.get("cross_complete", False)
        self.counts["cross_gained"] = b.get("cross_complete", False) and not a.get("cross_complete", False)
        self.flags = Counter()
        for kind, old, cur in (("hard", check.flags(a), check.flags(b)),
                               ("error", set(a["errors"]), set(b["errors"]))):
            for flag in old | cur:
                self.flags[kind, flag, "base"] = int(flag in old)
                self.flags[kind, flag, "candidate"] = int(flag in cur)
                self.flags[kind, flag, "added"] = int(flag in cur and flag not in old)
                self.flags[kind, flag, "removed"] = int(flag in old and flag not in cur)
        self.counts.update({"base_" + k: v for k, v in features(a).items()})
        self.counts.update(features(b))
        self.left = measures(a)
        self.right = measures(b)


@lru_cache(maxsize=8)
def weights(n):
    """Random multiplicity of each machine in an n-out-of-n cluster bootstrap."""
    return np.random.default_rng(SEED).multinomial(n, [1 / n] * n, size=DRAWS).astype(float)


def uncertainty(pairs):
    """Resample the same machine and all its cases on both sides, before division."""
    clusters = defaultdict(lambda: [0] * 7)
    for p in pairs:
        c = p.counts
        v = clusters[p.a["seed"]]
        for i, k in enumerate(("n", "base_fall", "fall", "new_fall", "new_hard", "base_pass", "passed")):
            v[i] += c[k]
    m = len(clusters)
    data = np.array([clusters[k] for k in sorted(clusters)], dtype=float)
    out = dict(draws=DRAWS if m > 1 else 0)
    sim = weights(m) @ data if m > 1 else np.empty((0, 7))
    n, old, cur, introduced, hard, p0, p1 = sim.T
    observations = data.sum(axis=0)
    size, a, b, added, bad, ok0, ok1 = observations
    for name, num, den, total, divisor in (
        ("fall_diff_pp", cur - old, n, b - a, size),
        ("new_fall_pct", introduced, n, added, size),
        ("new_hard_pct", hard, n, bad, size),
        ("pass_diff_pp", p1 - p0, n, ok1 - ok0, size),
        ("reduction_pct", old - cur, old, a - b, a),
    ):
        valid = den > 0
        if name == "reduction_pct":
            out["positive_base_draws"] = int(valid.sum())
        ratio = 100 * num[valid] / den[valid]
        lo, hi = np.percentile(ratio, (2.5, 97.5)) if len(ratio) else (None, None)
        out[name] = float(100 * total / divisor) if divisor else None
        out[name + "_lo"] = None if lo is None else float(lo)
        out[name + "_hi"] = None if hi is None else float(hi)
    return out


def grouped(groups, actor, base):
    parts = defaultdict(list)
    for key in sorted(groups):
        _, task, kind, stress = key
        a, b = groups[key][base], groups[key][actor]
        p = Pair(a, b)
        family = a["family"]
        slices = [
            ("all", "", "", "", ""),
            ("kind", kind, "", "", ""),
            ("task", "", task, "", ""),
            ("family", "", "", family, ""),
            ("kind_task", kind, task, "", ""),
            ("kind_family", kind, "", family, ""),
        ]
        if "weak" in a:
            slices.extend([("stress", "", "", "", stress),
                           ("kind_stress", kind, "", "", stress),
                           ("task_stress", "", task, "", stress)])
        for label in slices:
            parts[label].append(p)
    return parts


def summary(keys, pairs):
    counts = Counter()
    flags = Counter()
    for p in pairs:
        counts.update(p.counts)
        flags.update(p.flags)
    metrics = {k: counts[k] for k in NAMES}
    # Hash equality of q09 successes is the gate. ONNX is a comparison only.
    if keys["base"] != "code":
        metrics["protected"] = ""
    for prefix in ("base_", ""):
        for key in ("refused", "tilt10", "over039", "over_margin", "settled", "drop_episodes",
                    "limit_frames", "with_stop", "short_n", "full_short", "transition_n", "ordered",
                    "after_switch", "ended_across", "long_n", "arrival_window", "formal50", "advanced30",
                    "lateral50", "lateral30", "cycle_n", "cycles", "full50", "failed_p95", "failed_brake",
                    "stand_n", "full600", "failed_peak", "failed_drift", "failed_recovery",
                    *("class_" + k for k in CATEGORIES)):
            metrics[prefix + key] = counts[prefix + key]
    for k in ("wood_pass", "wood_changed_pass", "wood_on_success", "wood_lost",
              "wood_changed_failure", "wood_fixed", "new_tilt10", "cross_lost", "cross_gained"):
        metrics[k] = counts[k]
    n = counts["n"]
    metrics.update(machines=len({p.a["seed"] for p in pairs}),
                   base_pass_pct=100 * counts["base_pass"] / n, pass_pct=100 * counts["passed"] / n,
                   base_fall_pct=100 * counts["base_fall"] / n, fall_pct=100 * counts["fall"] / n)
    for k in ("fall", "base_fall", "new_fall", "new_hard"):
        metrics[k + "_machines"] = len({p.a["seed"] for p in pairs if p.counts[k]})
    reasons = []
    for kind, flag in sorted({(kind, flag) for kind, flag, _ in flags}):
        row = dict(keys, category=kind, flag=flag, n=n)
        for state in ("base", "candidate", "added", "removed"):
            row[state + "_n"] = flags[kind, flag, state]
        reasons.append(row)
    return dict(keys, **metrics), reasons


def percentile(ordered, frac):
    index = frac * (len(ordered) - 1)
    lower = int(index)
    if index == lower:
        return ordered[lower]
    return ordered[lower] + (ordered[lower + 1] - ordered[lower]) * (index - lower)


def describe(vals, prefix):
    data = sorted(vals)
    return {
        prefix + "_n": len(data),
        prefix + "_mean": fsum(data) / len(data) if data else None,
        prefix + "_p05": percentile(data, .05) if data else None,
        prefix + "_p95": percentile(data, .95) if data else None,
        prefix + "_max": data[-1] if data else None,
    }


def tails(keys, pairs):
    for metric in pairs[0].left:
        values = [(p.left[metric], p.right[metric]) for p in pairs]
        old = [a for a, _ in values if a is not None]
        cur = [b for _, b in values if b is not None]
        if not old and not cur:
            continue
        both = [(a, b) for a, b in values if a is not None and b is not None]
        yield dict(keys, metric=metric, n=len(pairs), **describe(old, "base"),
                   **describe(cur, "candidate"), **describe([b - a for a, b in both], "paired_delta"),
                   base_paired_mean=fsum(a for a, _ in both) / len(both) if both else None,
                   candidate_paired_mean=fsum(b for _, b in both) / len(both) if both else None)


def detail(suite, p):
    a, b = p.a, p.b
    d = dict(suite=suite, base=a["actor"], actor=b["actor"],
             **{k: a[k] for k in (*check.KEY, "family", "lag", "imu", "voltage")})
    d.update(added_hard=" ".join(sorted(check.flags(b) - check.flags(a))),
             removed_hard=" ".join(sorted(check.flags(a) - check.flags(b))),
             added_errors=" ".join(sorted(set(b["errors"]) - set(a["errors"]))),
             removed_errors=" ".join(sorted(set(a["errors"]) - set(b["errors"]))),
             protected=p.counts["protected"] if a["actor"] == "code" else None,
             changed=p.counts["changed"], new_jump=p.counts["new_jump"])
    for key in ("new_fall", "new_hard", "lost", "gained", "rescued", "full_rescue",
                "new_tilt10", "cross_lost", "cross_gained", "active", "on_success", "wood_changed_pass"):
        d[key] = p.counts[key]
    for prefix, r in (("base_", a), ("", b)):
        d[prefix + "cross_class"] = transition(r)
        d[prefix + "hard"] = " ".join(r["hard"])
        d[prefix + "errors"] = " ".join(r["errors"])
        for k in ("success", "fall", "refused", "ticks", "first10", "over_ticks", "excess", "jump",
                  "trigger", "first_trigger", "slip_mm", "tilt", "power_proxy", "stop_mm", "settled",
                  "arrival", "after_steps", "ended_across", "cross_complete", "dx", "peak_y", "yaw95",
                  "advanced30", "completed_cycles", "brake95_mm", "gross_m", "steps", "trajectory"):
            d[prefix + k] = r.get(k)
    return d


@dataclass
class Tables:
    groups: list = field(default_factory=list)
    reasons: list = field(default_factory=list)
    tails: list = field(default_factory=list)
    intervals: list = field(default_factory=list)
    cases: list = field(default_factory=list)
    special: list = field(default_factory=list)
    gates: dict = field(default_factory=dict)

    def add(self, suite, groups, actor):
        audit = check.audit(groups, actor)
        self.gates[suite] = {k: audit[k] for k in ("counts", "regress", "cross_regress", "protected_gates")}
        for base in REFS:
            if base not in next(iter(groups.values())):
                continue
            for (axis, kind, task, family, stress), pairs in grouped(groups, actor, base).items():
                keys = dict(suite=suite, base=base, actor=actor, axis=axis, kind=kind, task=task,
                            family=family, stress=stress)
                group, reasons = summary(keys, pairs)
                self.groups.append(group)
                self.reasons.extend(reasons)
                self.tails.extend(tails(keys, pairs))
                if axis in ("all", "kind", "task", "family", "stress"):
                    self.intervals.append(dict(keys, n=group["n"], machines=group["machines"], **uncertainty(pairs)))
                if axis == "all":
                    if base == "code":
                        check.require(all(group[k] == audit["counts"][k] for k in NAMES), "audit disagreement")
                    for p in pairs:
                        row = detail(suite, p)
                        self.cases.append(row)
                        if row["task"] in ("stand", "cycle", "long16", "long20"):
                            self.special.append(row)
