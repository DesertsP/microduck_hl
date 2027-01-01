"""Refine the existing idle parameters on two separated pushes and quiet tails."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import holdsearch as h
from .evolve import Search
from .panel import hist
from .score import angles
from .simulator import deadline, inputs


def measure(task):
    batch, i = task
    x, _ = inputs(i, 975, 0.0)
    a = np.random.default_rng([734, i]).uniform(0, 2 * np.pi)
    for t, theta in ((170, a), (645, a + np.pi / 2)):
        x[t : t + 5, 7:9] = 0.9 * np.array([np.cos(theta), np.sin(theta)])
    out = []
    for p in batch:
        h.s.reset(i, i % 4)
        y = h.s.run(h.control, x, p, early=True)
        if len(y) < len(x) or np.any(y[:, 15]):
            out.append([400, 1, 0, 0, 0, 0, 0, 0])
            continue
        th = angles(y)[0]
        worst = max(th[250:490].max(), th[725:].max())
        path = y[:, 11:13] * 1000
        tail = path[340:645].sum(0) + path[815:].sum(0)
        push = path[170:340].sum(0) + path[645:815].sum(0)
        expected = (path[:170].sum(0) + 30 * (push + 660 / 465 * tail)).max()
        shift = np.linalg.norm(y[:, :2], axis=1).max() * 1000
        # Saturating tail cost to avoid sacrificing the common distribution.
        jitter = abs(np.diff(y[340:645, 50:64], axis=0)).mean() * 1000
        load = np.max(np.abs(y[340:645, 50:64] - y[340:645, 22:36]).mean(0))
        cost = (
            0.45 * expected
            + 0.38 * max(expected - 39, 0)
            + 0.6 * th.max()
            + 0.26 * shift
            + 3 * jitter
            + 20 * load
        )
        cost += (
            14 * max(worst - 2.9, 0)
            + 4 * max(th.max() - 6.2, 0)
            + 9 * max(shift - 15, 0)
        )
        out.append(
            [min(350, cost), 0, expected, tail.max(), th.max(), worst, shift, jitter]
        )
    return out


def run(name, jobs, gens, seed):
    root = Path("runs") / name
    root.mkdir(exist_ok=False)
    p = np.array(hist("hold01", 35))
    sd = np.r_[
        0.011,
        0.014,
        0.019,
        0.013,
        0.022,
        0.185,
        0.014,
        0.135,
        0.013,
        0.157,
        0.014,
        0.138,
        0.045,
        1.95,
        0.008,
        0.035,
        0.19,
        0.0016,
        0.004,
        0.009,
        0.093,
        0.002,
        0.00065,
        0.022,
        0.0014,
        0.009,
        0.00044,
    ]
    limits = np.column_stack((p - 3.5 * sd, p + 3.5 * sd))
    limits[[17, 18, 26], 0] = 0
    limits[23, 1] = 0.989
    limits[24, 0] = 0.00025
    pop = Search(p, sd, limits, seed)
    count = 0
    start = time.monotonic()
    past = []
    with (
        ProcessPoolExecutor(jobs, initializer=h.init) as pool,
        (root / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            ps = pop.propose(24)
            ps[-1] = p
            pop.z[-1] = 0.0
            n = 8 if g < 28 else 12 if g < 56 else 16
            ids = list(range(580000 + 24 * g, 580000 + 24 * g + n))
            if len(past) > 2:
                ids += list(map(int, pop.rng.choice(past, 2, replace=False)))
            tasks = [(b, i) for i in ids for b in np.split(ps, 8)]
            data = np.array(list(pool.map(measure, tasks))).reshape(len(ids), 24, -1)
            count += 24 * len(ids)
            cost = data[:, :, 0]
            base = cost[:, -1:]
            delta = (cost - base) / (1 + 0.012 * base)
            loss = (
                delta.mean(0)
                + 0.32 * np.percentile(delta, 90, axis=0)
                + 0.09 * delta.max(0)
            )
            k = loss.argmin()
            past = (past + [ids[cost[:n, k].argmax()]])[-24:]
            pop.update(loss)
            r = {
                "gen": g,
                "evals": count,
                "seconds": time.monotonic() - start,
                "loss": float(loss[k]),
                "metrics": data[:, k].mean(0).tolist(),
                "best": ps[k].tolist(),
                "seeds": ids,
            }
            f.write(json.dumps(r) + "\n")
            f.flush()
            np.savez(root / f"g{g}.npz", params=ps, data=data, loss=loss)
            if g % 5 == 0:
                print(
                    g,
                    count,
                    np.round(r["metrics"], 3),
                    round(r["seconds"], 1),
                    flush=True,
                )


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:]))
