"""Record matched action outcomes with actual balance and physical-effect checks."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import skills
from .arena import Arena
from .simulator import deadline

REF = ["sitstand", "crouch", "ground_pick", "kick_left", "kick_right", "roulade"]


def init(group):
    global sim, actors
    sim = Arena()
    f = skills.build()
    actors = {}
    if group == "reference":
        for name in REF:
            actors[name] = {"ref": (skills.reference(name, f), skills.base(name))}
    else:
        from .moves import panel

        for name, batch in panel(group).items():
            actors[name] = {key: (f, p) for key, p in batch.items()}


def trial(arg):
    i, name, world, profile = arg
    out = []
    for label, (fn, p) in actors[name].items():
        _y, r = skills.evaluate(sim, fn, p, name, i, world, profile)
        out.append(
            {
                "skill": name,
                "seed": i,
                "world": world,
                "profile": profile,
                "label": label,
                **r,
            }
        )
    return out


def summarize(rows):
    q = defaultdict(list)
    for r in rows:
        q["/".join(r[k] for k in ("skill", "label", "world", "profile"))].append(r)
    result = {}
    for k, z in q.items():
        result[k] = {
            "n": len(z),
            "pass": sum(r["success"] for r in z),
            "effect": sum(not r["errors"] for r in z),
            "hard": sum(bool(r["hard"]) for r in z),
            "fail": Counter(v for r in z for v in r["hard"] + r["errors"]),
            "p95": {
                key: float(np.percentile([r[key] for r in z if key in r] or [0], 95))
                for key in ("tilt", "jump", "foot_force", "body_force", "excess")
            },
        }
    return result


def run(out, group, first, n, jobs):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    init(group)
    tasks = [
        (i, k, "nominal", "export") for i in range(first, first + n) for k in actors
    ]
    start = time.monotonic()
    rows = []
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(group,)) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for j, rs in enumerate(pool.map(trial, tasks, chunksize=2)):
            for r in rs:
                f.write(json.dumps(r) + "\n")
            rows.extend(rs)
            if (j + 1) % 256 == 0:
                deadline()
                print(j + 1, len(tasks), round(time.monotonic() - start, 1), flush=True)
                f.flush()
    (root / "summary.json").write_text(json.dumps(summarize(rows), indent=1))


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:]))
