"""Trajectory search using only development observations for an autonomous get-up primitive."""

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
from .panel import hist
from .rise_world import Rise
from .score import angles
from .simulator import HERE, deadline

# Intersect the left and sign-flipped right limits in target coordinates.
LIMITS = np.array(
    [
        [-0.39, 0.39],
        [-0.26, 0.40],
        [-1.06, 1.91],
        [-1.49, 1.5],
        [-1.60, 0.72],
        [-1.81, 0.65],
        [-1.80, 1.12],
        [-1.8, 1.8],
    ]
)
STEPS = 7


def build():
    return ct.CDLL(
        str(compile_c(HERE / "rise.c", extra=[HERE / "quiet.h", HERE / "hold.h"]))
    ).control


def pack(vec, period=13, wait=52):
    p = np.zeros(64 + 8 * STEPS)
    p[:5] = [wait, period, STEPS, 18, 0.18]
    p[16:43] = hist("hold01", 35)
    p[64:] = vec
    return p


def init():
    global sim, act, base
    sim = Rise()
    act = build()
    base = pack(np.zeros(8 * STEPS))


def measure(y, h, p):
    tilt, _ = angles(y)
    start = int(p[0])
    end = int(p[0] + p[1] * p[2] + p[3])
    load = y[:, 7:9]
    vel = y[:, 95]
    support = (load >= 0.2).all(1) & (y[:, 94] < 0.2)
    reached = np.flatnonzero((tilt < 15) & support)
    win = bool(
        len(y) >= end + 70
        and not np.any(y[:, 15])
        and tilt[-50:].max() < 8
        and support[-50:].all()
        and np.linalg.norm(y[-50:, :2] - y[-51, :2], axis=1).max() < 0.015
    )
    if len(y) < end + 70 or np.any(y[:, 15]):
        return [300.0, 0.0, 180.0, 180.0, 0.0, 0.0, 0.0, 0.0]
    # Keep reward dense while lying down, crossing the tipping point and balancing.
    region = tilt[start:]
    stable = np.convolve(region, np.ones(12) / 12, mode="valid").min()
    height = y[start:, 2].max()
    avg = tilt[-55:].mean()
    double = float(support[-50:].mean())
    evidence = 0 if len(reached) else 8.0
    speed = vel.max()
    loadmax = y[start:, 94].max()
    leg = np.max(np.linalg.norm(np.diff(y[:, 64:78], axis=0), axis=1))
    cap = np.sqrt(h[:, 18:].mean(0)).max()
    cost = (
        0.19 * region.min()
        + 0.32 * stable
        + 0.16 * tilt[end - 25 : end + 10].mean()
        + 0.49 * avg
        + 0.12 * tilt[-50:].max()
        + 6 * (1 - double)
        - 85 * min(height, 0.122)
        + evidence
        + 0.25 * max(speed - 13, 0)
        + 0.04 * max(loadmax - 35, 0)
        + 3 * leg
        + 4 * cap
        - 24 * int(win)
    )
    return [cost, int(win), stable, avg, double, speed, loadmax, cap]


def trial(arg):
    side, seed, period, level, vecs = arg
    p = base
    p[1] = period
    n = int(p[0] + p[1] * p[2] + p[3]) + 90
    out = []
    for v in vecs:
        p[64:] = v
        x, h = sim.pose(seed, side, n, level=level)
        y = sim.run(act, x, p)
        out.append(measure(y, h, p))
    return out


def center(side):
    a = np.zeros((STEPS, 8))
    a[:, 1] = -0.03
    a[:, 2:7] = np.array(
        [
            [0.0, 0.0, 0.0, 0.0, 0.0],
            [-0.8, -0.9, 0.25, -1.0, -0.5],
            [0.25, 1.3, 0.55, -1.3, 0.3],
            [0.76, 1.1, 0.35, -1.0, 0.2],
            [0.52, 0.92, 0.60, -0.25, 0.15],
            [0.27, 0.42, 0.26, 0.0, 0.1],
            [0.06, 0.02, 0.04, -0.06, 0.18],
        ]
    )
    if side == "front":
        a[:4, 2:7] = [
            [0.52, 0.8, 0.41, 0.5, -0.6],
            [1.2, 1.4, 0.6, 0.55, -0.9],
            [-0.74, 1.08, 0.58, 0.3, -1.1],
            [-0.62, 0.81, 0.7, -0.45, -0.7],
        ]
    return a


def optimize(folder, side, period, jobs, gens, seed=34001, source=None):
    root = Path("runs") / folder
    root.mkdir(exist_ok=False)
    c = center(side)
    width = np.array([0.14, 0.13, 0.73, 0.75, 0.56, 0.71, 0.63, 0.4])
    scale = np.outer([1.0, 1.0, 1.0, 1.0, 0.83, 0.55, 0.28], width)
    if source is not None:
        name, g = source.split("/")
        c = np.array(hist(name, int(g))).reshape(STEPS, 8)
        scale *= 0.28
    search = Search(c.ravel(), scale.ravel(), np.tile(LIMITS, (STEPS, 1)), seed)
    total = 0
    t = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init) as pool,
        (root / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            pop = 60
            poses = search.propose(pop)
            if g < 4 and source is None:
                poses[-15:] = np.clip(
                    search.rng.uniform(LIMITS[:, 0], LIMITS[:, 1], (15, STEPS, 8)),
                    *LIMITS.T,
                ).reshape(15, -1)
                search.z = (poses - search.center) / search.scale
            num = 1 if g < 32 else 2 if g < 58 else 4 if g < 85 else 6
            if source is not None:
                num = max(3, num)
            ids = ([0] if num < 4 else []) + list(
                range(350000 + g * 10, 350000 + g * 10 + num - int(num < 4))
            )
            level = 0.35 if g < 60 else 0.8
            batch = [
                (side, i, period, level, part)
                for i in ids
                for part in np.split(poses, 30)
            ]
            vals = np.array(list(pool.map(trial, batch))).reshape(len(ids), pop, -1)
            cost = vals[:, :, 0].mean(0) + 0.18 * vals[:, :, 0].max(0)
            search.update(cost)
            k = cost.argmin()
            best = vals[:, k].mean(0)
            total += len(ids) * pop
            record = {
                "side": side,
                "period": period,
                "gen": g,
                "evals": total,
                "seconds": time.monotonic() - t,
                "cost": cost[k],
                "best": poses[k].tolist(),
                "metrics": best.tolist(),
                "wins": int(vals[:, :, 1].sum()),
                "seeds": ids,
            }
            f.write(json.dumps(record) + "\n")
            f.flush()
            np.savez(root / f"g{g}.npz", params=poses, measure=vals, cost=cost)
            if g % 5 == 0:
                print(
                    g,
                    total,
                    np.round(best[:5], 2),
                    record["wins"],
                    round(record["seconds"], 1),
                    flush=True,
                )
            if (root / "retire").exists():
                break


if __name__ == "__main__":
    optimize(
        sys.argv[1],
        sys.argv[2],
        *map(int, sys.argv[3:6]),
        *([int(sys.argv[6])] if len(sys.argv) > 6 else []),
        **({"source": sys.argv[7]} if len(sys.argv) > 7 else {}),
    )
