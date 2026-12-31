"""Search low-chatter stationary equilibria. No reference trajectory input."""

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
from .score import angles
from .simulator import HERE, Sim, deadline, inputs


def init():
    global sim, action
    sim = Sim()
    action = ct.CDLL(str(compile_c(HERE / "quiet.c", extra=[HERE / "quiet.h"]))).control


def evaluate(args):
    p, seed, frames = args
    sim.reset(int(seed), int(seed) % 4)
    x, _ = inputs(int(seed), frames, 0.0)
    r = np.random.default_rng(seed)
    for i in range(155, frames - 125, 300):
        a = r.uniform(-np.pi, np.pi)
        x[i : i + 5, 7:9] = 0.9 * np.array([np.cos(a), np.sin(a)])
    y = sim.run(action, x, p, early=True)
    if len(y) != frames or np.any(y[:, 15]):
        return 120 + 15 * (1 - len(y) / frames)
    theta, heading = angles(y)
    peak = theta.max()
    drift = np.sqrt((y[:, :2] ** 2).sum(1)).max() * 1000
    steady = theta[100:]
    # Penalize total contact-path motion on both sides, even across lift-offs.
    creep = (1e6 * (y[100:, 11:13] * (y[100:, 7:9] > 0.2)).mean(0)).max()
    tails = np.percentile(steady, 97)
    recovery = max([theta[235::300].max(initial=0), theta[-50:].max()])
    return (
        0.12 * peak
        + 0.18 * tails
        + 0.23 * steady.mean()
        + 0.024 * drift
        + 0.15 * abs(heading[-1])
        + 2.7 * creep
        + 5 * max(creep - 1.08, 0)
        + 2.0 * max(recovery - 3.0, 0)
        + 2.8 * max(tails - 3.35, 0)
        + max(peak - 9.0, 0)
        + 0.8 * max(drift - 25, 0)
    )


def run(folder, mode, jobs, gens):
    center = np.array(
        [
            0.02,
            0.03,
            0.0,
            0.016,
            0.048,
            0.20,
            0.01,
            -0.28,
            0.0,
            0.33,
            0.01,
            -0.22,
            0.16,
            12,
            0.0,
            0.0,
            0.0,
            0.014,
            0.045,
            0.0,
            0.0,
        ]
    )
    scale = np.array(
        [
            0.042,
            0.04,
            0.05,
            0.04,
            0.055,
            0.36,
            0.028,
            0.29,
            0.018,
            0.32,
            0.023,
            0.32,
            0.10,
            6,
            0.027,
            0.07,
            0.35,
            0.009,
            0.028,
            0.055,
            0.20,
        ]
    )
    if mode == 1:
        center[:17] = json.loads(
            Path("runs/stand01/history.jsonl").read_text().splitlines()[55]
        )["best"]
        scale[:17] *= 0.44
        center[17:19] = 0.01, 0.022
    limits = np.vstack([LIMITS, [[0, 0.04], [0, 0.18], [-0.22, 0.22], [-0.75, 0.75]]])
    limits[0, 0] = -0.18
    pop = Search(center, scale, limits, 680 + mode)
    base = Path("runs") / folder
    base.mkdir(exist_ok=False)
    t = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init) as pool,
        (base / "history.jsonl").open("w") as f,
    ):
        for i in range(gens):
            deadline()
            n = 40
            params = pop.propose(n)
            N, T = (8, 400) if i < 40 else (12, 760) if i < 80 else (16, 1100)
            seeds = range(80000 + i * 20, 80000 + i * 20 + N)
            work = [(p, seed, T) for seed in seeds for p in params]
            loss = np.array(list(pool.map(evaluate, work, chunksize=2))).reshape(N, n)
            cost = (
                loss.mean(0)
                + 0.28 * loss.max(0)
                + 0.3 * np.percentile(loss, 90, axis=0)
            )
            pop.update(cost)
            top = cost.argmin()
            record = {
                "gen": i,
                "frames": T,
                "best": params[top].tolist(),
                "cost": cost.tolist(),
                "loss": loss[:, top].tolist(),
                "seconds": time.monotonic() - t,
            }
            f.write(json.dumps(record) + "\n")
            f.flush()
            np.savez(base / f"g{i}.npz", params=params, loss=loss)
            if i % 5 == 0:
                print(i, round(cost[top], 2), round(record["seconds"], 2), flush=True)
            if (base / "retire").exists():
                break


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:]))
