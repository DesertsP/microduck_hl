"""Refine the extension/tuck timing against real simultaneous foot clearance."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import takeoff as up
from .simulator import deadline


def init():
    global initial
    initial = up.base()
    up.search.init()


def params(v, base=None):
    p = up.design(initial if base is None else base, v[:44])
    p[3] = v[44]
    z = p[64:].reshape(-1, 14)
    z[22:26, 2:7] += v[45:50]
    z[22:26, 11:14] = -z[22:26, 2:5]
    return p


def trial(args):
    i, vs = args
    s = up.search.s
    out = []
    for v in vs:
        y, r = up.search.skills.evaluate(s, up.search.fn, params(v), "hop_stable", i)
        if "effect" not in r:
            out.append([800, 0, 1, 180, 0, 0, 0])
            continue
        tilt = up.angles(y)[0]
        z = s.trace
        sl = slice(76, 102)
        feet = z[sl, 17:19].min(1) * 1000
        rise = (y[sl, 2] - y[35:50, 2].mean()) * 1000
        force = z[sl, 12:15].max(1)
        free = (force == 0) & (tilt[sl] < 23)
        air = up.search.skills.streak(free)
        lift = max(feet[free], default=0)
        height = max(rise[free], default=0)
        # Leave a real margin at both ends. Reward no-force consecutive frames.
        q = (
            1.1 * np.clip(feet, -1, 9)
            + 0.38 * np.clip(rise, -5, 15)
            - np.minimum(2.6 * force, 7)
        )
        best = float((q[:-1] + q[1:]).max() * 0.5)
        ok = r["success"] and air >= 2 and lift >= 5 and height >= 10
        cost = (
            0.52 * tilt.max()
            + 0.18 * tilt.mean()
            + 0.43 * tilt[-25:].max()
            + 40 * bool(r["hard"])
            + 12 * ("balance" in r["errors"])
        )
        cost += (
            0.2 * max(0, r["foot_force"] - 15)
            + 0.08 * r["joint_speed"]
            + 18 * (v[44] - 0.35)
        )
        cost -= (
            1.9 * best
            + 4 * min(3, air)
            + 1.7 * min(7, lift)
            + 1.1 * min(height, 13)
            + 0.9 * min(14, rise.max())
            + 27 * ok
        )
        out.append([cost, int(ok), int(bool(r["hard"])), tilt.max(), air, lift, height])
    return out


def run(out, first, jobs, gens, seed, pre):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    d, g = pre.split("_")
    center = np.array(up.hist(d, int(g)))
    if len(center) == 44:
        center = np.r_[center, 0.424, np.zeros(5)]
    sd = np.r_[
        np.tile([0.075, 0.093, 0.09, 0.12, 0.095], 6),
        0.11,
        0.012,
        0.12,
        0.013,
        0.10,
        0.014,
        0.13,
        0.016,
        0.16,
        0.018,
        0.35,
        0.30,
        0.38,
        0.66,
        0.023,
        0.085,
        0.103,
        0.093,
        0.111,
        0.104,
    ]
    bounds = np.column_stack([center - 3 * sd, center + 3 * sd])
    bounds[44] = [0.30, 0.49]
    bounds[40:44] = [[2, 6], [1, 4], [1, 5], [2, 5]]
    if d != "jump04":
        sd *= 0.50
    solver = up.Search(center, sd, bounds, seed)
    start = time.monotonic()
    total = 0
    with (
        ProcessPoolExecutor(jobs, initializer=init) as pool,
        (root / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            n = 1 if g < 24 else 3 if g < 46 else 6 if g < 73 else 9
            if d != "jump04":
                n = max(4, n)
            ids = [0] if n == 1 else list(range(first + 12 * g, first + 12 * g + n))
            vs = solver.propose(48)
            tasks = [(i, b) for i in ids for b in np.split(vs, 16)]
            a = np.array(list(pool.map(trial, tasks))).reshape(n, 48, -1)
            loss = a[:, :, 0].mean(0) + 0.1 * a[:, :, 0].max(0)
            solver.update(loss)
            k = loss.argmin()
            total += 48 * n
            row = {
                "gen": g,
                "skill": "hop_stable",
                "evals": total,
                "loss": float(loss[k]),
                "seeds": ids,
                "wins": int(a[:, :, 1].sum()),
                "best": vs[k].tolist(),
                "metrics": a[:, k].mean(0).tolist(),
                "seconds": time.monotonic() - start,
            }
            f.write(json.dumps(row) + "\n")
            f.flush()
            np.savez(root / f"g{g}.npz", params=vs, measures=a, loss=loss)
            if not g % 5:
                print(
                    g,
                    total,
                    row["wins"],
                    np.round(row["metrics"], 2),
                    round(row["seconds"], 2),
                    flush=True,
                )


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:6]), sys.argv[6])
