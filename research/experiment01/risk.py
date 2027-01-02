"""Summarize development safety screens without averaging away severe failures."""

import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np


def quant(a, key):
    x = [r[key] for r in a if r.get(key) is not None]
    if not x:
        return None
    return np.percentile(x, [50, 95, 99, 100]).round(6).tolist()


def bundle(a):
    counts = {
        k: sum(r[k] for r in a)
        for k in [
            "hard",
            "fall",
            "limit",
            "early",
            "brake_fail",
            "complete",
            "start",
            "settle",
        ]
    }
    counts.update(
        n=len(a),
        cases=Counter(r["case"] for r in a if r["hard"]),
        seeds=[r["seed"] for r in a if r["hard"]],
    )
    z = {
        k: quant(a, k)
        for k in ("delta", "delta99", "tilt", "rms", "stop", "slip", "late_peak")
    }
    support = {}
    for i in (0, 1, 2):
        b = [r for r in a if r["double"] == i]
        support[i] = {
            "n": len(b),
            "fall": sum(r["fall"] for r in b),
            "stop": quant(b, "stop"),
        }
    return {"counts": counts, "median95_99max": z, "support": support}


def analyze(run):
    root = Path("runs") / run
    rows = [json.loads(r) for r in (root / "stats.jsonl").read_text().splitlines()]
    groups = defaultdict(list)
    for a in rows:
        groups[a["name"]].append(a)
    out = {}
    for key, group in groups.items():
        item = {}
        for mode in sorted({a["mode"] for a in group}):
            a = [r for r in group if r["mode"] == mode]
            part = bundle(a)
            part["families"] = [
                bundle([r for r in a if r["seed"] % 4 == i])["counts"] for i in range(4)
            ]
            part["speeds"] = {
                str(v): bundle([r for r in a if r["vx"] == v])["counts"]
                for v in (0.12, 0.16, 0.2)
            }
            item[mode] = part
        out[key] = item
    (root / "risk.json").write_text(json.dumps(out, indent=1))
    for k, v in out.items():
        print(
            k,
            *(
                f"{m}: {u['counts']['complete']}/{u['counts']['n']} h{u['counts']['hard']} late{u['counts']['brake_fail']} p95={u['median95_99max']['stop'][1] * 1000:.1f}"
                for m, u in v.items()
            ),
        )
    return out


if __name__ == "__main__":
    analyze(sys.argv[1])
