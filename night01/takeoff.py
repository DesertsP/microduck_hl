"""Symmetric crouch, extension, tuck and landing. Reward simultaneous unloading.
Use true contacts only for development scoring, never as a controller signal."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import jump
from . import move_search as search
from .evolve import Search
from .panel import hist
from .score import angles
from .simulator import deadline


def base():
    p = jump.template()
    a = search.skills.base("hop_stable", 60)
    a[:64] = p[:64]
    a[1] = 60
    a[3] = 0.405
    a[64:] = np.repeat(p[64:].reshape(-1, 14), 3, axis=0).ravel()
    return a


def design(p, v):
    a = p.copy()
    z = a[64:].reshape(-1, 14)
    t = 26
    for k in range(6):
        if k == 0:
            start, end = 18, 26
        else:
            start = t
            if k == 5:
                end = 50
            else:
                t += round(v[k + 39])
                end = t
        z[start:end, 2:7] = v[k * 5 : k * 5 + 5]
    z[:, 9:] = -z[:, :5]
    a[8:18] = v[30:40]
    return a


def init(p):
    global start
    search.init()
    start = p


def evaluate(arg):
    i, w, b = arg
    out = []
    for v in b:
        p = design(start, v)
        y, d = search.skills.evaluate(search.s, search.fn, p, "hop_stable", i, w)
        if "effect" not in d:
            out.append([800, 0, 1, 0, 0, 0, 0, 0])
            continue
        th = angles(y)[0]
        z = search.s.trace
        sl = slice(76, 101)
        rise = d["effect"]["rise"]
        f = z[sl, 12:15].sum(1)
        feet = z[sl, 17:19].min(1)
        mask = th[sl] < 22
        free = (z[sl, 15] == 0) & mask
        air = search.skills.streak(free)
        lift = feet[free].max(initial=0.0)
        quality = 1000 * np.minimum(feet, 0.012) - 1.8 * np.minimum(f, 8)
        quality[~mask] = -30.0
        coast = max(-15, float((quality[:-1] + quality[1:]).max() * 0.5))
        vel = np.clip(np.diff(z[sl, 29]).max() / 0.02, 0, 0.6)
        loss = (
            0.32 * th.max()
            + 0.12 * th.mean()
            + 0.32 * th[-25:].max()
            + 23 * bool(d["hard"])
            + 9 * ("balance" in d["errors"])
        )
        loss += (
            0.07 * max(0, d["foot_force"] - 20)
            + 0.1 * d["joint_speed"]
            + min(7, 80 * np.linalg.norm(y[-1, :2]))
        )
        loss -= (
            2.6 * coast
            + 9 * vel
            + 140 * min(0.017, rise)
            + min(4, air) * 4
            + min(0.012, lift) * 600
        )
        ok = d["success"] and air >= 2 and lift >= 0.005
        loss -= 25 * ok
        out.append(
            [loss, int(ok), int(bool(d["hard"])), coast, air, lift, rise, th.max()]
        )
    return out


def run(out, jobs, gens, seed, pre=None):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    p = base()
    center = np.r_[
        0.63,
        0.99,
        0.49,
        -0.09,
        0.26,
        0.02,
        -0.78,
        -0.18,
        -0.35,
        0.21,
        -0.25,
        -0.76,
        -0.18,
        0.07,
        0.24,
        0.67,
        1.0,
        0.50,
        0.15,
        0.23,
        0.39,
        0.58,
        0.31,
        0.01,
        0.24,
        0.38,
        0.56,
        0.26,
        -0.09,
        0.28,
        p[8:18],
        4,
        2,
        4,
        5,
    ]
    width = np.r_[
        np.outer(
            [0.55, 1.0, 1.0, 1.0, 0.85, 0.5], [0.167, 0.231, 0.142, 0.18, 0.15]
        ).ravel(),
        0.14,
        0.02,
        0.12,
        0.02,
        0.18,
        0.023,
        0.10,
        0.02,
        0.23,
        0.02,
        1.1,
        0.75,
        1.15,
        1.15,
    ]
    lim = np.column_stack([center - 3 * width, center + 3 * width])
    lim[-4:] = [[2, 7], [1, 4], [2, 6], [2, 6]]
    if pre:
        d, g = pre.split("_")
        center = np.array(hist(d, int(g)))
        width *= 0.48
    pop = Search(center, width, lim, seed)
    t = time.monotonic()
    total = 0
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(p,)) as pool,
        (root / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            n = 1 if g < 24 else 3 if g < 45 else 5 if g < 68 else 8
            if pre:
                n = max(4, n)
            ps = pop.propose(48)
            ids = [0] if n == 1 else list(range(591000 + g * 11, 591000 + g * 11 + n))
            tasks = [(i, "nominal", b) for i in ids for b in np.split(ps, 16)]
            vals = np.array(list(pool.map(evaluate, tasks))).reshape(n, 48, -1)
            loss = vals[:, :, 0].mean(0) + 0.11 * vals[:, :, 0].max(0)
            pop.update(loss)
            total += n * 48
            k = loss.argmin()
            r = {
                "skill": "hop_stable",
                "evals": total,
                "gen": g,
                "loss": float(loss[k]),
                "best": ps[k].tolist(),
                "wins": int(vals[:, :, 1].sum()),
                "metrics": vals[:, k].mean(0).tolist(),
                "seeds": ids,
                "seconds": time.monotonic() - t,
            }
            f.write(json.dumps(r) + "\n")
            f.flush()
            if g % 5 == 0:
                print(
                    g,
                    r["wins"],
                    total,
                    np.round(r["metrics"], 3),
                    round(r["seconds"], 1),
                    flush=True,
                )


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:5]), *sys.argv[5:])
