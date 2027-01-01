"""Standing under intermittent pushes. Penalize total motion on *both* feet
without resets, peak load, support excursions and long recovery tails.
"""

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
from .evolve import LIMITS, Search
from .panel import hist
from .score import angles
from .simulator import HERE, Sim, deadline, inputs


def build():
    return ct.CDLL(
        str(
            compile_c(
                HERE / "relief.c",
                extra=[HERE / f for f in ("hold.h", "quiet.h", "relief.h")],
            )
        )
    ).control


def init():
    global s, fn
    s = Sim()
    fn = build()


def setup(i, n):
    x, _ = inputs(i, n, 0.0)
    rng = np.random.default_rng([i, 904])
    start = 180
    for j in range(start, n - 150, 500):
        a = rng.integers(8) * np.pi * 0.25
        x[j : j + 5, 7:9] = 0.9 * np.array([np.cos(a), np.sin(a)])
    return x


def evaluate(arg):
    i, n, params = arg
    x = setup(i, n)
    scores = []
    for p in params:
        s.reset(i, i % 4)
        y = s.run(fn, x, p, early=True)
        if len(y) != n or y[:, 15].any():
            scores.append([100 + 50 * (1 - len(y) / n), 1, 0, 0, 0, 0, 0, 0])
            continue
        tilt, _ = angles(y)
        crest = tilt.max()
        recover = max(tilt[j + 80 : j + 140].max() for j in range(180, n - 150, 500))
        shift = np.linalg.norm(y[:, :2], axis=1).max() * 1000
        # Total paths without support-state reset, projected to 60 pushes.
        path = y[:, 11:13] * (y[:, 7:9] > 0.2) * 1e3
        expected = path[:150].sum(0) + path[150:].sum(0) * (30000 / (n - 150))
        slip = expected.max()
        foot = (abs(y[150:, 13:15] - y[149, 13:15])).max() * 1000
        effort = np.abs(y[150:, 50:64] - y[150:, 22:36]).mean(0).max()
        jitter = abs(np.diff(y[150:, 50:64], axis=0)).mean() * 1000
        loss = (
            0.058 * slip
            + 0.19 * max(slip - 35, 0)
            + 0.21 * crest
            + 0.08 * shift
            + 0.1 * foot
            + 2.5 * max(recover - 2.9, 0)
            + 5.0 * max(recover - 3.65, 0)
            + 0.7 * max(crest - 6, 0)
            + 1.1 * max(shift - 20, 0)
            + 8 * max(effort - 0.1, 0)
            + 0.2 * jitter
        )
        scores.append([loss, 0, slip, crest, recover, shift, effort, jitter])
    return scores


def initial(mode):
    ref = np.array(hist("hold01", 35))
    # Trim targets in radians on servo position error, update per quiet frame.
    center = np.r_[ref, -0.109, 0.0, 0.048, 0.0, 0.009, 0.26, 0.18, 0.08, 0.33, 0.12]
    scale = np.array(
        [
            0.027,
            0.034,
            0.038,
            0.023,
            0.072,
            0.35,
            0.044,
            0.32,
            0.046,
            0.31,
            0.028,
            0.21,
            0.12,
            3.0,
            0.022,
            0.12,
            0.40,
            0.003,
            0.014,
            0.034,
            0.20,
            0.011,
            0.0025,
            0.11,
            0.007,
            0.024,
            0.0025,
            0.018,
            0.01,
            0.031,
            0.016,
            0.005,
            0.25,
            0.23,
            0.22,
            0.31,
            0.8,
        ]
    )
    limits = np.vstack(
        [
            LIMITS,
            [
                [0, 0.03],
                [0, 0.1],
                [-0.17, 0.17],
                [-1, 1],
                [0.003, 0.08],
                [0, 0.04],
                [0.25, 0.998],
                [0.0004, 0.12],
                [-0.15, 0.15],
                [0, 0.02],
                [-0.16, -0.04],
                [-0.06, 0.06],
                [-0.06, 0.15],
                [-0.035, 0.035],
                [0.001, 0.045],
                [-0.8, 0.8],
                [-0.8, 0.8],
                [-0.5, 0.6],
                [-0.8, 1.6],
                [-3.0, 3.0],
            ],
        ]
    )
    limits[0, 0] = -0.21
    limits[4, 0] = -0.31
    limits[15] = [-0.50, 0.50]
    if mode == 1:
        center[27:] = [-0.112, 0.0, 0.047, 0.0, 0.009, 0.0, 0.0, 0.0, 0.0, 0.0]
        scale[32:] = 0.000001
    if mode == 2:
        center[:27] = hist("hold01", 99)
        scale *= 0.55
    return Search(center, scale, limits, 2590 + mode)


def run(out, mode, jobs, gens):
    base = Path("runs") / out
    base.mkdir(exist_ok=False)
    search = initial(mode)
    t = time.monotonic()
    total = 0
    with (
        ProcessPoolExecutor(jobs, initializer=init) as pool,
        (base / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            pop = 36
            params = search.propose(pop)
            count, n = (10, 650) if g < 25 else (14, 1150) if g < 60 else (20, 1650)
            first = 195000 + g * 30
            seeds = list(range(first, first + count))
            tasks = [(i, n, p) for i in seeds for p in np.split(params, 9)]
            data = np.array(list(pool.map(evaluate, tasks))).reshape(count, pop, -1)
            loss = data[:, :, 0]
            cost = (
                loss.mean(0)
                + 0.35 * np.percentile(loss, 90, axis=0)
                + 0.25 * loss.max(0)
            )
            best = cost.argmin()
            search.update(cost)
            total += pop * count
            np.savez(
                base / f"g{g}.npz", params=params, seeds=seeds, data=data, cost=cost
            )
            rec = {
                "gen": g,
                "evals": total,
                "seconds": time.monotonic() - t,
                "cost": cost[best],
                "best": params[best].tolist(),
                "summary": data[:, best].mean(0).tolist(),
                "worst": data[:, best].max(0).tolist(),
            }
            f.write(json.dumps(rec) + "\n")
            f.flush()
            if g % 5 == 0:
                print(
                    g,
                    total,
                    round(cost[best], 2),
                    round(rec["summary"][2], 2),
                    round(rec["seconds"], 2),
                    flush=True,
                )


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:]))
