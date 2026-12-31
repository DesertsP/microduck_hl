"""Offline optimization of stopping impulses on held command histories."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import ctypes as ct
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .build import compile_c
from .evolve import Search
from .options import poly
from .score import angles, dist
from .simulator import HERE, Sim, deadline, inputs


def build():
    return ct.CDLL(
        str(
            compile_c(
                HERE / "brake.c",
                extra=[HERE / k for k in ("nav.c", "linear.h", "quiet.h")],
            )
        )
    ).control


def init():
    global s, control, cfg
    s = Sim()
    control = build()
    cfg = [
        poly(None, "sen11", pose=pose) for pose in [("stand01", 96), ("quiet02", 86)]
    ]
    for p in cfg:
        p[18] = 1


def evaluate(task):
    ps, i = task
    r = np.random.default_rng(i)
    j = int(r.integers(152, 245))
    vx = r.choice([0.16, 0.2])
    x, _ = inputs(i, j + 100, vx)
    p = cfg[i % 2]
    p[3] = r.uniform(0.12, 0.24)
    p[7] = r.uniform(0.014, 0.05)
    p[8] = r.uniform(-0.006, 0.028)
    rows = []
    for params in ps:
        p[19:53] = params
        s.reset(i, i % 4)
        y = s.run(control, x, p, early=True)
        if len(y) < len(x) or y[:, 15].any():
            rows.append([120.0, 0.0, 0.0, 0.0, 1.0])
            continue
        foot = (y[-25:, 7:9].min(axis=1) < 0.2).sum()
        tilt, _ = angles(y[j:])
        drift = dist(y[j:, :2] - y[j - 1, :2]) * 1e3
        peak = drift.max()
        end = dist(y[-25:, :2] - y[-26, :2]).max() * 1e3
        cost = (
            0.65 * peak
            + 0.18 * drift.mean()
            + 0.17 * drift[30:].max()
            + 1.65 * max(peak - 26, 0)
            + 0.42 * tilt.max()
            + 0.8 * max(tilt.max() - 7, 0)
            + 5.0 * max(end - 5.0, 0)
            + 5.0 * np.sqrt(foot)
        )
        rows.append([cost, peak, end, tilt.max(), 0.0])
    return rows


def run(out, jobs, gens):
    scale = np.array(
        [
            0.027,
            0.027,
            0.04,
            0.04,
            0.05,
            0.05,
            0.035,
            0.035,
            0.016,
            0.016,
            0.016,
            0.031,
            0.036,
            0.038,
            0.05,
            0.03,
            0.03,
        ]
    )
    scale = np.r_[scale, scale * 0.76]
    pop = Search(
        np.zeros_like(scale), scale, np.column_stack([-4 * scale, 4 * scale]), 399
    )
    base = Path("runs") / out
    base.mkdir(exist_ok=False)
    t = time.monotonic()
    total = 0
    with (
        ProcessPoolExecutor(jobs, initializer=init) as pool,
        (base / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            size = 40
            params = pop.propose(size)
            count = 16 if g < 35 else 24 if g < 75 else 40
            seeds = list(range(158000 + g * 60, 158000 + g * 60 + count))
            tasks = [(p, i) for i in seeds for p in np.split(params, 10)]
            data = np.array(list(pool.map(evaluate, tasks))).reshape(
                len(seeds), size, -1
            )
            loss = data[:, :, 0]
            cost = (
                loss.mean(0)
                + 0.17 * loss.max(0)
                + 0.55 * np.percentile(loss, 90, axis=0)
                + 0.02 * ((params / scale) ** 2).sum(1)
            )
            top = cost.argmin()
            pop.update(cost)
            total += size * len(seeds)
            best = data[:, top]
            rec = {
                "gen": g,
                "seconds": time.monotonic() - t,
                "evals": total,
                "best": params[top].tolist(),
                "cost": cost[top],
                "summary": best.mean(0).tolist(),
                "worst": best.max(0).tolist(),
            }
            np.savez(
                base / f"g{g}.npz", params=params, seeds=seeds, data=data, cost=cost
            )
            f.write(json.dumps(rec) + "\n")
            f.flush()
            if g % 5 == 0:
                print(
                    g,
                    total,
                    round(cost[top], 2),
                    np.round(best[:, 1].mean(), 2),
                    round(rec["seconds"], 1),
                    flush=True,
                )
            if (base / "retire").exists():
                break


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:]))
