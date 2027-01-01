"""Paired causal contrasts for the separate component suites.
Signed terminal comparisons use pairs reaching both prescribed endpoints.
All failures and peak observations stay in unconditional totals.
"""

import csv
import json
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

from .revision import dual


def load(folder):
    base = Path("runs") / folder
    d = json.loads((base / "design.json").read_text())
    data = {}
    for line in (base / "stats.jsonl").read_text().splitlines():
        r = dual(json.loads(line))
        key = r["seed"], r["name"], r["task"], r["vx"]
        if key in data:
            raise ValueError(key)
        data[key] = r
    planned = {0, *range(d["first"], d["first"] + d["n"])}
    if {k[0] for k in data} != planned or len(data) != len(d["cases"]) * len(
        planned
    ) * 3:
        raise ValueError("incomplete panel")
    for i in planned:
        for test in d["cases"]:
            for t, vx in (("stand", 0.0), ("long", 0.16), ("long", 0.2)):
                if data[i, test, t, vx]["fixed"] != data[i, "nominal", t, vx]["fixed"]:
                    raise ValueError("unpaired")
    return d, data


def med(values):
    return round(float(np.median(values)), 6) if len(values) else None


def closed(r):
    if r["task"] == "stand":
        return r["ticks"] == 30000
    return "travel_s" in r


def describe(policy, key, a, b):
    # b = nominal with identical seed and command; a = changed.
    def count(z, flag):
        return sum(flag in r["hard"] + r["errors"] for r in z)

    def delta(z, q):
        return [r[q] - v[q] for r, v in z]

    complete = [(r, v) for r, v in zip(a, b, strict=True) if closed(r) and closed(v)]
    paired = list(zip(a, b, strict=True))
    n = len(a)
    k = sum(r["success"] for r in a)
    result = {
        "policy": policy,
        "name": key[0],
        "task": key[1],
        "vx": key[2],
        "n": n,
        "passed": k,
        "percent": round(k * 100 / n, 4),
        "change_pp": round((k - sum(r["success"] for r in b)) * 100 / n, 4),
        "wins": sum(r["success"] and not v["success"] for r, v in paired),
        "losses": sum(v["success"] and not r["success"] for r, v in paired),
        "advanced30": sum(r["advanced30"] for r in a) if key[1] == "long" else None,
        "closed": sum(closed(r) for r in a),
        "paired_closed": len(complete),
        "hard": sum(bool(r["hard"]) for r in a),
    }
    for flag in [
        "fall",
        "slide",
        "limit",
        "support",
        "invalid",
        "solver",
        "no_lift",
        "truncated",
        "distance",
        "lateral",
        "heading",
        "start",
        "brake",
        "settle",
        "both_feet",
        "steps",
        "peak",
        "drift",
        "recovery",
    ]:
        result[flag] = count(a, flag)
        result["net_" + flag] = count(a, flag) - count(b, flag)
    for q in [
        "slip",
        "tilt",
        "peak_displacement",
        "peak_lateral",
        "yaw95",
        "recovered",
        "stop",
        "final_y",
        "final_yaw",
        "travel_s",
    ]:
        ends = q in ("stop", "final_y", "final_yaw", "travel_s")
        usable = [r[q] for r in a if q in r and (not ends or closed(r))]
        ps = [(r, v) for r, v in (complete if ends else paired) if q in r and q in v]
        result[q + "_median"] = med(usable)
        result[q + "_p95_abs"] = (
            round(float(np.percentile(np.abs(usable), 95)), 6) if usable else None
        )
        result[q + "_delta"] = med(delta(ps, q))
        if q in ("peak_lateral", "final_y", "final_yaw", "slip", "tilt"):
            result[q + "_paired_complete_delta"] = med(
                delta([(r, v) for r, v in complete if q in r and q in v], q)
            )
    for q in ("final_x", "final_y", "final_yaw", "ticks"):
        result["observed_" + q] = med([r[q] for r in a])
        result["observed_" + q + "_delta"] = med(delta(paired, q))
    if "peak_loss" in a[0]:
        for q in ("lo_v", "min_pre_v", "clamp_fraction", "peak_loss", "rms"):
            result[q] = med([max(r[q]) if isinstance(r[q], list) else r[q] for r in a])
        windows = [
            (r, v) for r, v in complete if r["ticks"] >= 2000 and v["ticks"] >= 2000
        ]
        result["window_n"] = len(windows)
        for idx, name in enumerate(
            ["voltage", "heat", "tilt", "slip", "y", "yaw", "x"], 2
        ):
            for stage in ["first", "last"]:
                result[stage + "_" + name] = med([r[stage][idx] for r, v in windows])
                result[stage + "_" + name + "_delta"] = med(
                    [r[stage][idx] - v[stage][idx] for r, v in windows]
                )
    return result


def table(data, policy):
    groups = defaultdict(list)
    for i, name, t, vx in data:
        if i != 0:
            groups[name, t, vx].append(i)
    for key, ids in sorted(groups.items()):
        name, t, vx = key
        a = [data[i, name, t, vx] for i in ids]
        b = [data[i, "nominal", t, vx] for i in ids]
        yield describe(policy, key, a, b)


def write(path, rows):
    with path.open("x", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def make(out, reference, candidate=None):
    d0, ref = load(reference)
    base = Path("runs") / out
    base.mkdir(exist_ok=False)
    records = list(table(ref, "onnx"))
    zero = [
        dict(policy="onnx", **r)
        for k, r in ref.items()
        if k[0] == 0 and "policy" not in r
    ]
    if candidate:
        d1, cand = load(candidate)
        if d0["cases"] != d1["cases"] or set(cand) != set(ref):
            raise ValueError("mismatch")
        for k, r in cand.items():
            if any(r.get(z) != ref[k].get(z) for z in ("fixed", "config")):
                raise ValueError(k)
        if (
            reference.startswith("weights")
            and (Path("runs") / candidate / "audit.jsonl").read_bytes()
            != (Path("runs") / reference / "audit.jsonl").read_bytes()
        ):
            raise ValueError("inertia mismatch")
        records += list(table(cand, "code"))
        zero.extend(
            dict(policy="code", **r)
            for k, r in cand.items()
            if k[0] == 0 and "policy" not in r
        )
    write(base / "effects.csv", records)
    (base / "zero.json").write_text(json.dumps(zero))
    print("conditions", len(records), "reference records", len(ref), "zero", len(zero))


if __name__ == "__main__":
    make(*sys.argv[1:])
