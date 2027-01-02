"""Independent physics route. Population search, common virtual machines within a generation."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import argparse
import ctypes as ct
import json
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .build import compile_c
from .score import angles, sliding
from .simulator import HERE, Sim, deadline, inputs

# Biases (leg roll, hip, knee, ankle, neck), PD gains, low pass, onset and auxiliary head.
CENTER = np.array(
    [
        0.015,
        0,
        0,
        0,
        0.074,
        0.52,
        0.028,
        -0.20,
        0.0,
        -0.08,
        -0.01,
        -0.18,
        0.14,
        8,
        -0.005,
        0,
        -0.2,
    ]
)
SCALE = np.array(
    [
        0.033,
        0.04,
        0.05,
        0.043,
        0.061,
        0.50,
        0.042,
        0.39,
        0.03,
        0.45,
        0.032,
        0.40,
        0.1,
        5,
        0.025,
        0.09,
        0.45,
    ]
)
LIMITS = np.array(
    [
        [-0.085, 0.12],
        [-0.16, 0.16],
        [-0.18, 0.18],
        [-0.16, 0.16],
        [-0.16, 0.25],
        [-0.9, 2.8],
        [-0.15, 0.20],
        [-1.65, 1.65],
        [-0.16, 0.16],
        [-1.65, 1.65],
        [-0.14, 0.14],
        [-1.65, 1.65],
        [0.024, 0.68],
        [1.0, 30.0],
        [-0.1, 0.1],
        [-0.4, 0.4],
        [-2.0, 2.0],
    ]
)


def init():
    global sim, action
    sim = Sim()
    action = ct.CDLL(
        str(compile_c(HERE / "balance.c", extra=[HERE / "balance.h"]))
    ).control


def evaluate(args):
    p, seed, frames = args
    sim.reset(int(seed), int(seed) % 4)
    x, _ = inputs(int(seed), frames, 0.0)
    r = np.random.default_rng(seed)
    for i in range(180, frames - 125, 315):
        a = r.uniform(-np.pi, np.pi)
        x[i : i + 5, 7:9] = 0.9 * np.array([np.cos(a), np.sin(a)])
    y = sim.run(action, x, p, early=True)
    if len(y) != frames or np.any(y[:, 15]):
        return 50.0 + 5 * (1.0 - len(y) / frames)
    theta, heading = angles(y)
    peak = theta.max()
    drift = np.sqrt((y[:, :2] ** 2).sum(1)).max() * 1000
    steady = theta[100:]
    # Rate of accumulated load-weighted contact motion, in micrometres / tick.
    creep = 1e6 * sliding(y[100:]) / (frames - 100)
    tails = np.percentile(steady, 97)
    recovery = max([theta[260::315].max(initial=0), theta[-60:].max()])
    return (
        0.17 * peak
        + 0.34 * tails
        + 0.23 * steady.mean()
        + 0.045 * drift
        + 0.08 * abs(heading[-1])
        + 0.7 * creep
        + 1.8 * max(creep - 1.1, 0)
        + 2.0 * max(recovery - 3.0, 0)
        + 1.7 * max(tails - 3.45, 0)
        + max(peak - 9.0, 0)
        + 0.9 * max(drift - 25, 0)
    )


class Search:
    def __init__(self, center, scale, limits, seed):
        self.center, self.scale, self.limits = center, scale, limits
        self.rng = np.random.default_rng(seed)
        n = len(center)
        self.mean = np.zeros(n)
        self.cov = np.eye(n)
        self.elites = np.zeros((1, n))

    def propose(self, n):
        z = self.rng.multivariate_normal(self.mean, self.cov, n)
        z[: len(self.elites)] = self.elites
        z[len(self.elites)] = self.mean
        x = np.clip(self.center + z * self.scale, *self.limits.T)
        self.z = (x - self.center) / self.scale
        return x

    def update(self, scores):
        best = self.z[np.argsort(scores)[: max(5, len(scores) // 5)]]
        self.elites = best[:3].copy()
        delta = best.mean(0) - self.mean
        self.mean += 0.8 * delta
        self.cov = (
            0.76 * self.cov
            + 0.22 * np.cov(best.T)
            + 0.19 * np.outer(delta, delta)
            + np.eye(len(delta)) * 0.00016
        )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("directory")
    ap.add_argument("--gens", type=int, default=110)
    ap.add_argument("--jobs", type=int, default=10)
    ap.add_argument("--seed", type=int, default=311)
    args = ap.parse_args()
    directory = Path("runs") / args.directory
    directory.mkdir(exist_ok=False)
    pop = Search(CENTER, SCALE, LIMITS, args.seed)
    t = time.monotonic()
    evals = 0
    with (
        ProcessPoolExecutor(args.jobs, initializer=init) as pool,
        (directory / "history.jsonl").open("w") as f,
    ):
        for gen in range(args.gens):
            deadline()
            n = 48
            params = pop.propose(n)
            seeds = np.arange(
                70000 + gen * 24,
                70000 + gen * 24 + (8 if gen < 32 else 12 if gen < 72 else 20),
            )
            frames = 500 if gen < 32 else 850 if gen < 72 else 1550
            work = [(p, seed, frames) for seed in seeds for p in params]
            loss = np.array(list(pool.map(evaluate, work, chunksize=2))).reshape(
                len(seeds), n
            )
            cost = (
                loss.mean(0)
                + 0.3 * loss.max(0)
                + 0.35 * np.percentile(loss, 90, axis=0)
            )
            pop.update(cost)
            i = cost.argmin()
            evals += len(work)
            record = {
                "gen": gen,
                "frames": frames,
                "seeds": seeds.tolist(),
                "best": params[i].tolist(),
                "cost": cost.tolist(),
                "loss": loss[:, i].tolist(),
                "evals": evals,
                "seconds": time.monotonic() - t,
            }
            f.write(json.dumps(record) + "\n")
            f.flush()
            np.savez(directory / f"g{gen}.npz", params=params, loss=loss)
            if gen % 5 == 0:
                print(
                    gen,
                    evals,
                    round(cost[i], 2),
                    round(np.median(cost), 2),
                    round(record["seconds"], 2),
                    flush=True,
                )


if __name__ == "__main__":
    main()
