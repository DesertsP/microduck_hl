"""Reusable development comparisons. Never reads formal seeds."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .hybrid import Rig, pack
from .score import assess
from .simulator import deadline, inputs


def hist(run, g):
    return json.loads(
        (Path("runs") / run / "history.jsonl").read_text().splitlines()[g]
    )["best"]


def settings(name):
    if name == "balance":
        return (
            "hybrid.c",
            {
                f"{run}-{g}": pack(stand=hist(run, g))
                for run in ["stand01", "quiet02"]
                for g in (30, 55, 79, 86, 92, 96, 101, 107)
                if g
                < len((Path("runs") / run / "history.jsonl").read_text().splitlines())
            },
            [("stand", 0.0)],
        )
    from .options import library

    return library(name)


def init(group):
    global rig, par
    src, par, _ = settings(group)
    rig = Rig(src)


def evaluate(arg):
    name, task, vx, seed = arg
    x, stops = inputs(seed, task, vx)
    y = rig.trial(par[name], seed, x, stopx=10 if task == "long" else 0)
    score = assess(y, task, stops)
    return dict(name=name, task=task, vx=vx, seed=seed, **score)


def report(rows):
    keys = (
        "slip",
        "tilt",
        "peak_displacement",
        "dx",
        "dy",
        "yaw",
        "travel_s",
        "peak_lateral",
        "yaw95",
        "final_y",
        "final_yaw",
        "stop",
        "stop95",
        "onset",
    )
    out = {}
    for k in sorted({(r["name"], r["task"], r["vx"]) for r in rows}):
        a = [r for r in rows if (r["name"], r["task"], r["vx"]) == k]
        metrics = {}
        for q in keys:
            v = np.array([r[q] for r in a if r.get(q) is not None])
            if len(v):
                metrics[q] = np.round(
                    [np.median(v), np.percentile(abs(v), 95), np.max(abs(v))], 6
                ).tolist()
        errors = Counter(err for r in a for err in r["hard"] + r["errors"])
        out["/".join(map(str, k))] = {
            "n": len(a),
            "passed": sum(r["success"] for r in a),
            "hard": sum(bool(r["hard"]) for r in a),
            "fail": errors,
            "median_abs95_absmax": metrics,
        }
    return out


def run(folder, group, first, n, jobs):
    base = Path("runs") / folder
    base.mkdir(exist_ok=False)
    t = time.monotonic()
    _src, params, cases = settings(group)
    args = [
        (name, task, vx, i)
        for i in range(first, first + n)
        for task, vx in cases
        for name in params
    ]
    print(len(args), flush=True)
    rows = []
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(group,)) as pool,
        (base / "stats.jsonl").open("x") as f,
    ):
        for j, r in enumerate(pool.map(evaluate, args)):
            f.write(json.dumps(r) + "\n")
            rows.append(r)
            if (j + 1) % 128 == 0:
                deadline()
                f.flush()
                print(len(rows), round(time.monotonic() - t, 2), flush=True)
    (base / "summary.json").write_text(json.dumps(report(rows), indent=1))
    print("done", len(rows), round(time.monotonic() - t, 2), flush=True)


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], *map(int, sys.argv[3:]))
