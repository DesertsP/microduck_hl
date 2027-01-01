"""Full causal recovery trials. The walk ONNX has no recovery mode."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import guarded
from .rise_world import Rise
from .simulator import deadline

SIDES = ("front", "back", "left", "right")


def init(keys):
    global sim, ctrl, params
    sim = Rise()
    ctrl = guarded.build()
    params = {k: guarded.constants(*k.split("/")) for k in keys if k != "onnx"}


def evaluate(task):
    name, i, side, world, settled = task
    if name == "onnx":
        x, h = sim.pose(i, side, n=500, world=world, settled=settled)
        y = sim.run(name, x)
        r = guarded.assess(y, h, sim.state)
    else:
        r = guarded.run(sim, ctrl, params[name], i, side, world, settled)
    return {
        "candidate": name,
        "seed": i,
        "side": side,
        "world": world,
        "settled": settled,
        **r,
    }


def summarize(rows):
    groups = defaultdict(list)
    for r in rows:
        key = "|".join(
            [r["candidate"], r["world"], "floor" if r["settled"] else "lift", r["side"]]
        )
        groups[key].append(r)
    result = {}
    for key, group in groups.items():
        wins = [r for r in group if r["success"]]
        result[key] = {
            "n": len(group),
            "wins": len(wins),
            "recovered": sum(r["phase"] == 6 for r in group),
            "lockout": Counter(r["reason"] for r in group if r["phase"] == 7),
            "mask": Counter(r["mask"] for r in group),
            "start": sum(r["started"] for r in group),
            "pct": [
                np.percentile([r[k] for r in group], [50, 95, 100]).tolist()
                for k in [
                    "body_force",
                    "foot_force",
                    "peak_speed",
                    "jump",
                    "rms",
                    "end_tilt",
                    "drift",
                ]
            ],
        }
    return result


def panel(folder, keys, first, n, jobs, stress=False):
    root = Path("runs") / folder
    root.mkdir(exist_ok=False)
    keys = keys.split(",")
    cases = [("nominal", True), ("nominal", False)]
    if stress:
        cases += [
            (k, True)
            for k in (
                "ankleMount+1",
                "ankleMount-1",
                "LKneeWeak",
                "RKneeWeak",
                "warm10",
                "lowSagFloor",
                "LLoadWeak",
                "RLoadWeak",
            )
        ]
    tasks = [
        (k, i, d, w, z)
        for i in range(first, first + n)
        for w, z in cases
        for d in SIDES
        for k in keys
    ]
    rows = []
    start = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(keys,)) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for j, row in enumerate(pool.map(evaluate, tasks, chunksize=2)):
            f.write(json.dumps(row) + "\n")
            rows.append(row)
            if (j + 1) % 256 == 0:
                deadline()
                f.flush()
                print(j + 1, len(tasks), round(time.monotonic() - start, 1), flush=True)
    (root / "summary.json").write_text(json.dumps(summarize(rows), indent=1))


if __name__ == "__main__":
    panel(*sys.argv[1:3], *map(int, sys.argv[3:]))
