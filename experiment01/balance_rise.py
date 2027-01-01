"""Feedback and compact get-up trajectory selection, using only measured gyro and gravity."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import direction
from . import rise_search as up
from .evolve import Search
from .simulator import HERE, deadline


def source():
    body = (HERE / "rise.c").read_text()
    needle = "        double err=u[i]-s[10+i];"
    assert body.count(needle) == 1
    body = body.replace(
        needle, "        if(i==0 && p[5]>.5)landing(p,t,o,u);\n" + needle
    )
    body = body.replace('#include "hold.h"', "")
    return (HERE / "landing.h").read_text() + "\n" + body


def build():
    pre = (
        (HERE / "hold.h")
        .read_text()
        .replace('#include "quiet.h"', (HERE / "quiet.h").read_text())
    )
    return direction.library(pre + "\n" + source(), "land").control


def initial(key, n):
    name, g = key.split("_")
    p = np.r_[up.pack(up.hist(name, int(g)), 11, wait=46), np.zeros(120)]
    p[64 : 64 + 8 * n] = p[64 + 8 * (7 - n) : 120].copy()
    p[64 + 8 * n : 120] = 0
    p[2] = n
    return p


def reference(p):
    rows = []
    sim = up.Rise()
    fn = build()
    j = int(p[0] + p[2] * p[1]) - 6
    for i in range(395000, 395096):
        x, h = sim.pose(i, "back", j + 115)
        y = sim.run(fn, x, p)
        if up.measure(y, h, p)[1]:
            rows.append(y[j : j + 40, [19, 17]])
    if len(rows) < 16:
        raise ValueError(len(rows))
    p[160:240] = np.median(rows, axis=0).ravel()
    p[5] = 1.0
    return len(rows)


def init():
    global sim, fn
    sim = up.Rise()
    fn = build()


def trial(batch):
    seed, world, ps = batch
    values = []
    for p in ps:
        x, h = sim.pose(seed, "back", int(p[0] + p[1] * p[2] + 120), world)
        y = sim.run(fn, x, p)
        m = up.measure(y, h, p)
        if m[0] != 300:
            t = int(p[0] + p[1] * p[2])
            # Prefer trajectories far from tipping, stall and impact boundaries.
            m[0] += (
                0.17 * up.angles(y)[0][t + 17 : t + 42].mean()
                + 0.06 * m[6]
                + 0.25 * m[5]
            )
        values.append(m)
    return values


def load(key):
    folder, g = key.split("_")
    return np.array(
        json.loads(
            (Path("runs") / folder / "history.jsonl").read_text().splitlines()[int(g)]
        )["best"]
    )


def optimize(out, start, n, mode, seed, jobs, gens):
    # The original compiled landing clamp was not an identity at zero gain.
    # Never inherit the two invalid populations, including queued requests.
    if start.split("_")[0] in ("land01", "land02"):
        start = "back02_84"
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    num = 0
    if start.startswith("back"):
        p = initial(start, n)
        num = reference(p)
    else:
        p = load(start)
        assert n == p[2]
    (root / "design.json").write_text(
        json.dumps(
            {
                "mode": mode,
                "seed": seed,
                "source": start,
                "count": num,
                "params": p.tolist(),
            }
        )
    )
    idx = np.arange(120, 160)
    limits = np.tile([-2.4, 2.4], (40, 1))
    scale = np.full(40, 0.56)
    if mode in ["keys", "combo", "heated"]:
        if mode == "keys":
            idx, limits, scale = idx[:0], limits[:0], scale[:0]
        else:
            scale *= 0.3
        idx = np.r_[idx, np.arange(64, 64 + 8 * n)]
        scale = np.r_[
            scale, np.tile([0.046, 0.045, 0.125, 0.114, 0.135, 0.13, 0.15, 0.21], n)
        ]
        limits = np.vstack([limits, np.tile(up.LIMITS, (n, 1))])
    if mode == "robust":
        scale *= 0.41
    if mode == "heated":
        scale *= 0.39
    search = Search(p[idx], scale, limits, seed)
    pop = 48
    total = 0
    start_time = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init) as pool,
        (root / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            m = 6 if g < 25 else 10 if g < 55 else 16
            if mode == "heated":
                m = 12 if g < 32 else 20 if g < 73 else 28
            z = search.propose(pop)
            z[-1] = p[idx]
            search.z[-1] = 0.0
            poses = np.tile(p, (pop, 1))
            poses[:, idx] = z
            seeds = list(range(410000 + g * 20, 410000 + g * 20 + m))
            worlds = ["nominal"] * m
            if mode == "heated":
                seeds = list(range(535000 + g * 32, 535000 + g * 32 + m))
                stress = [
                    "LLegHot20",
                    "RLegHot20",
                    "mixedFault",
                    "lowSagFloor",
                    "LLoadWeak",
                    "RLoadWeak",
                    "jitter",
                    "LKneeWeak",
                    "RKneeWeak",
                    "LAnkleLag10",
                    "RAnkleLag10",
                    "warm20",
                ]
                for j in range(m):
                    if (j + g) % 3:
                        worlds[j] = stress[(j + 5 * g + g // 4) % len(stress)]
            if mode in ["robust", "combo"]:
                for j in range(1, m, 3):
                    worlds[j] = [
                        "lowSagFloor",
                        "LKneeWeak",
                        "RKneeWeak",
                        "warm10",
                        "LLoadWeak",
                        "RLoadWeak",
                        "ankleMount+1",
                        "ankleMount-1",
                    ][(j + g) % 8]
            batches = [
                (i, w, b)
                for i, w in zip(seeds, worlds, strict=True)
                for b in np.split(poses, 16)
            ]
            vals = np.array(list(pool.map(trial, batches))).reshape(m, pop, -1)
            costs = vals[:, :, 0].mean(0) + 0.1 * vals[:, :, 0].max(0)
            search.update(costs)
            k = costs.argmin()
            total += pop * m
            r = {
                "gen": g,
                "evals": total,
                "seeds": seeds,
                "worlds": worlds,
                "wins": int(vals[:, :, 1].sum()),
                "metrics": vals[:, k].mean(0).tolist(),
                "best": poses[k].tolist(),
                "seconds": time.monotonic() - start_time,
            }
            f.write(json.dumps(r) + "\n")
            f.flush()
            np.savez(root / f"g{g}.npz", params=poses, measure=vals, cost=costs)
            if not g % 5:
                print(
                    g,
                    total,
                    r["wins"],
                    np.round(r["metrics"][:5], 2),
                    round(r["seconds"], 1),
                    flush=True,
                )


if __name__ == "__main__":
    optimize(
        sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4], *map(int, sys.argv[5:])
    )
