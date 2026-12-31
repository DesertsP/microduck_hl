"""Robust stationary servo search, calibrated by continuous loaded paths."""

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
from .evolve import LIMITS, SCALE, Search
from .panel import hist
from .score import angles
from .simulator import HERE, Sim, deadline, inputs


def init():
    global s, control
    s = Sim()
    control = ct.CDLL(
        str(compile_c(HERE / "hold.c", extra=[HERE / "hold.h", HERE / "quiet.h"]))
    ).control


def evaluate(task):
    ps, i, n = task
    x, _ = inputs(i, n, 0.0)
    r = np.random.default_rng(i)
    for k in range(155, n - 140, 500):
        a = r.uniform(-np.pi, np.pi)
        x[k : k + 5, 7:9] = 0.9 * np.array([np.cos(a), np.sin(a)])
    values = []
    for p in ps:
        s.reset(i, i % 4)
        y = s.run(control, x, p, early=True)
        if len(y) < n or np.any(y[:, 15]):
            values.append([90 + 20 * (1 - len(y) / n), 1, 0, 0, 0, 0, 0])
            continue
        tilt, _ = angles(y)
        h = tilt.max()
        worst = max(tilt[k + 75 : k + 135].max() for k in range(155, n - 140, 500))
        tmean = tilt[100:].mean()
        drift = np.sqrt((y[:, :2] ** 2).sum(1)).max() * 1e3
        path = y[:, 11:13] * (y[:, 7:9] > 0.2) * 1e3
        slip = path[125:].sum(0).max() * (30000 / (n - 125)) + path[:125].sum(0).max()
        # Control steady foot movement as well as the upper recovery tail.
        jitter = np.abs(np.diff(y[125:, 50:64], axis=0)).mean() * 1e3
        cost = (
            0.28 * h
            + 0.34 * tmean
            + 0.024 * drift
            + 0.06 * slip
            + 0.24 * max(slip - 37.0, 0)
            + 3.0 * max(worst - 2.7, 0)
            + 8.0 * max(worst - 3.65, 0)
            + 1.4 * max(h - 7.0, 0)
            + 0.9 * max(drift - 22.0, 0)
            + 0.08 * jitter
        )
        values.append([cost, 0, h, worst, drift, slip, jitter])
    return values


def run(out, mode, jobs, gens):
    if mode == 0:
        center = np.r_[hist("stand01", 96), 0.002, 0.018, 0.0, 0.0]
    else:
        center = np.array(hist("quiet02", 86))
    center = np.r_[center, 0.012, 0.004, 0.88, 0.012, 0.0, 0.0015]
    scale = np.r_[
        SCALE * 0.35,
        0.003,
        0.015,
        0.018,
        0.16,
        0.006,
        0.003,
        0.075,
        0.009,
        0.013,
        0.0015,
    ]
    limits = np.vstack(
        [
            LIMITS,
            [
                [0, 0.025],
                [0, 0.10],
                [-0.14, 0.14],
                [-1.0, 1.0],
                [0.002, 0.06],
                [0.0001, 0.03],
                [0.3, 0.999],
                [0.0005, 0.2],
                [-0.15, 0.15],
                [0, 0.015],
            ],
        ]
    )
    limits[0, 0] = -0.20
    limits[4, 0] = -0.24
    pop = Search(center, scale, limits, 1666 + mode)
    base = Path("runs") / out
    base.mkdir(exist_ok=False)
    t = time.monotonic()
    total = 0
    hard = []
    with (
        ProcessPoolExecutor(jobs, initializer=init) as pool,
        (base / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            size = 40
            params = pop.propose(size)
            count, n = (8, 625) if g < 36 else (12, 625) if g < 80 else (16, 1125)
            seeds = list(range(130000 + g * 40, 130000 + g * 40 + count))
            if hard:
                seeds += list(
                    map(
                        int,
                        pop.rng.choice(
                            hard, min(len(hard), max(2, count // 4)), replace=False
                        ),
                    )
                )
            tasks = [(p, i, n) for i in seeds for p in np.split(params, 10)]
            data = np.array(list(pool.map(evaluate, tasks))).reshape(
                len(seeds), size, -1
            )
            loss = data[:, :, 0]
            cost = (
                loss.mean(0)
                + 0.26 * loss.max(0)
                + 0.35 * np.percentile(loss, 90, axis=0)
            )
            top = cost.argmin()
            pop.update(cost)
            bad = loss[:count, top].argmax()
            if loss[bad, top] > 8:
                hard.append(seeds[bad])
            hard = hard[-45:]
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
                    np.round(best[:, 5].mean(), 2),
                    round(rec["seconds"], 1),
                    flush=True,
                )
            if (base / "retire").exists():
                break


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:]))
