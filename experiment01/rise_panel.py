"""Shared development panel for open-loop prepositioning and balancing trials."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import rise_search as up
from . import roll_search as roll
from .simulator import deadline


def select(batches):
    selection = {}
    for name in batches.split(","):
        rows = [
            json.loads(l)
            for l in (Path("runs") / name / "history.jsonl").read_text().splitlines()
        ]
        best = sorted(
            rows[len(rows) // 2 :], key=lambda r: r["metrics"][0] - 20 * r["metrics"][1]
        )
        ids = sorted(
            set([r["gen"] for r in best[:14]] + [r["gen"] for r in rows[-21::3]])
        )
        for i in ids:
            r = rows[i]
            selection[f"{name}_{i}"] = (r["side"], r["period"], r["best"])
    return selection


def init(rollover, cs):
    global cfg, mode
    cfg, mode = cs, rollover
    if mode:
        roll.init()
    else:
        up.init()


def trial(arg):
    key, i = arg
    d, period, v = cfg[key]
    if mode:
        sides = ["left", "right"] if d == "left" else [d]
        return [[s, *roll.trial((s, i, period, [v]))[0]] for s in sides]
    return [[d, *up.trial((d, i, period, 1.0, [v]))[0]]]


def run(directory, batches, first, num, jobs):
    root = Path("runs") / directory
    root.mkdir(exist_ok=False)
    cfg = select(batches)
    (root / "design.json").write_text(json.dumps(cfg))
    mode = batches.startswith("roll")
    tasks = [(name, i) for i in range(first, first + num) for name in cfg]
    info = {k: [] for k in cfg}
    start = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(mode, cfg)) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for j, (arg, rs) in enumerate(
            zip(tasks, pool.map(trial, tasks, chunksize=3), strict=True)
        ):
            for r in rs:
                info[arg[0]].append(r[1:])
                f.write(json.dumps([*arg, *r]) + "\n")
            if (j + 1) % 1024 == 0:
                deadline()
                f.flush()
                print(j + 1, len(tasks), round(time.monotonic() - start, 1), flush=True)
    summary = {}
    for k, x in info.items():
        a = np.array(x)
        summary[k] = {
            "n": len(x),
            "wins": int(a[:, 1].sum()),
            "mean": a.mean(0).tolist(),
            "p95": np.percentile(a, 95, axis=0).tolist(),
            "max": a.max(0).tolist(),
        }
    (root / "summary.json").write_text(json.dumps(summary, indent=1))
    for k in sorted(summary, key=lambda k: -summary[k]["wins"])[:4]:
        print(k, summary[k]["wins"], summary[k]["n"], np.round(summary[k]["p95"], 2))


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:]))
