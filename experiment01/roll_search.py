"""First phase of recovery. Target an observable, reproducible supine rest pose."""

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
from .rise_search import LIMITS
from .rise_world import Rise
from .simulator import HERE, deadline


def build():
    return ct.CDLL(
        str(compile_c(HERE / "roll.c", extra=[HERE / "quiet.h", HERE / "roll.h"]))
    ).control


def pack(v, period, flip=0):
    return np.r_[len(v) // 14, period, 0.155, flip, v]


def init():
    global sim, act
    sim = Rise()
    act = build()


def trial(arg):
    side, seed, period, vs = arg
    n = 45 + period * (len(vs[0]) // 14 + 1) + 50
    x, h = sim.pose(seed, side, n)
    out = []
    for i, v in enumerate(vs):
        if i:
            x, h = sim.pose(seed, side, n)
        p = pack(v, period, int(side == "right"))
        y = sim.run(act, x, p)
        if len(y) != n or np.any(y[:, 15]):
            out.append([400.0, 0, 0.0, 0.0, 0.0, 0.0, 0.0])
            continue
        gx = y[:, 19]
        loss = np.mean(1.0 + gx[-15:])
        motion = np.linalg.norm(y[-15:, 16:19], axis=1).mean()
        ok = bool(gx[-15:].max() < -0.955 and motion < 0.6)
        impact = float(y[45:, 94].max())
        speed = float(y[45:, 95].max())
        effort = np.sqrt(h[45:, 18:].mean(0)).max()
        cost = (
            48 * loss
            + 14 * (1 + gx.min())
            + 7 * (1 + gx[45:].mean())
            + 1.5 * min(3, motion)
            + 0.09 * max(impact - 18, 0)
            + 0.25 * max(speed - 10, 0)
            + 3 * effort
            + 0.2 * np.linalg.norm(v)
            - 30 * int(ok)
        )
        out.append([cost, int(ok), loss, motion, impact, speed, effort])
    return out


def optimize(name, side, d, n, jobs, gens, rng, source=None):
    path = Path("runs") / name
    path.mkdir(exist_ok=False)
    limits = np.vstack([LIMITS, [-0.30, 0.30], -LIMITS[:5, ::-1]])
    size = np.tile((limits[:, 1] - limits[:, 0]) * 0.29, n)
    c = np.zeros(n * 14)
    if source:
        folder, g = source.split("/")
        c = np.array(hist(folder, int(g)))
        size *= 0.23
    solver = Search(c, size, np.tile(limits, (n, 1)), rng)
    total = 0
    t = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init) as pool,
        (path / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            pop = 48
            z = solver.propose(pop)
            m = 1 if g < 16 else 3 if g < 38 else 6 if g < 60 else 10
            if source:
                m = max(m, 5)
            ids = [0] if m == 1 else list(range(362000 + g * 16, 362000 + g * 16 + m))
            batch = [
                ("right" if side == "left" and (seed + g) % 2 else side, seed, d, zz)
                for seed in ids
                for zz in np.split(z, 24)
            ]
            values = np.array(list(pool.map(trial, batch))).reshape(m, pop, -1)
            total += pop * m
            cost = values[:, :, 0].mean(0) + 0.24 * values[:, :, 0].max(0)
            k = cost.argmin()
            solver.update(cost)
            best = values[:, k].mean(0)
            result = {
                "gen": g,
                "period": d,
                "side": side,
                "evals": total,
                "seeds": ids,
                "metrics": best.tolist(),
                "wins": int(values[:, :, 1].sum()),
                "seconds": time.monotonic() - t,
                "best": z[k].tolist(),
            }
            f.write(json.dumps(result) + "\n")
            f.flush()
            np.savez(path / f"g{g}.npz", params=z, measure=values, cost=cost)
            if not g % 5:
                print(
                    g,
                    total,
                    np.round(best, 2),
                    result["wins"],
                    round(result["seconds"], 2),
                    flush=True,
                )


if __name__ == "__main__":
    optimize(*sys.argv[1:3], *map(int, sys.argv[3:8]), *sys.argv[8:])
