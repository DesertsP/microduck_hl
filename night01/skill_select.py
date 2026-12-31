"""Paired development panel for complete action variants, before bundle freeze."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
from pathlib import Path

import numpy as np

from . import moves, reach, skill_panel, skill_table
from .panel import hist


def shortlist(d, n=7):
    rows = [
        json.loads(l)
        for l in (Path("runs") / d / "history.jsonl").read_text().splitlines()
    ]
    recent = rows[len(rows) // 2 :]
    order = sorted(recent, key=lambda r: (-r["metrics"][1], r["metrics"][2], r["loss"]))
    seen = set()
    for r in [rows[-1], *order, *reversed(rows)]:
        g = r["gen"]
        if all(abs(j - g) >= 2 for j in seen):
            seen.add(g)
            yield r["skill"], f"{d}_{g}", np.asarray(r["best"], dtype=float)
        if len(seen) >= n:
            break


def selection(group):
    out = {}
    for d in group.split(","):
        if d == "basic":
            tabs = skill_table.panel("tables")
            for name, keys in {
                "sitstand": ["2-2", "0-0", "0-1", "1-2", "3-2", "2-3"],
                "roulade": ["1-2", "2-2", "3-2", "2-4"],
                "ground_pick": ["1-0", "2-0", "1-4", "2-4"],
            }.items():
                out[name] = {f"tab{k}": tabs[name][k] for k in keys}
        elif d == "kicks":
            for src in ("kickL01", "kickL02", "kickR01", "kickR02"):
                for name, label, v in shortlist(src, 5):
                    for n in ("kick_left", "kick_right"):
                        out.setdefault(n, {})[label] = moves.params(n, v)
        else:
            for name, label, p in shortlist(d):
                out.setdefault(name, {})[label] = p
    return out


def init(group):
    skill_panel.sim = skill_panel.Arena()
    f = reach.build()
    skill_panel.actors = {
        name: {key: (f, p) for key, p in z.items()}
        for name, z in selection(group).items()
    }


def get(name, label):
    if label.startswith("tab"):
        return skill_table.panel("tables")[name][label[3:]]
    d, g = label.split("_")
    a = np.array(hist(d, int(g)))
    return moves.params(name, a) if d.startswith("kick") else a


if __name__ == "__main__":
    skill_panel.init = init
    skill_panel.run(*sys.argv[1:3], *map(int, sys.argv[3:]))
