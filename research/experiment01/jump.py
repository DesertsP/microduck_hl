"""Build controlled impulses around the quasi-static leg solution.
Search punishes loss of balance before airtime. No environment data in the motion."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import move_search as search
from . import pose_refine as ref
from .evolve import Search
from .panel import hist
from .score import angles
from .simulator import deadline


def template():
    g = ref.ik.FootPose()
    a = g.pose()
    b = g.pose(0.029)
    b[4] += 0.064
    b[13] = -b[4]
    mid = g.pose(0.015)
    mid[4] += 0.038
    mid[13] = -mid[4]
    p = ref.ik.skills.base("hop_stable", 20)
    u = p[64:].reshape(-1, 14)
    u[:7] = np.linspace(a, b, 8)[1:]
    u[7:9] = b
    u[9:12] = a
    u[12:14] = mid
    u[14:] = np.linspace(mid, a, 6)
    p[3] = 0.36
    p[8:18] = [-0.14, 0.065, 0.05, 0, 1.10, 0.11, 0.4, -0.05, -0.3, -0.12]
    p[18] = 0.35
    return p


def params(p, v):
    a = p.copy()
    z = a[64:].reshape(-1, 14)
    for idx, sl in enumerate(
        [
            slice(6, 9),
            slice(9, 11),
            slice(11, 12),
            slice(12, 14),
            slice(14, 16),
            slice(16, 18),
        ]
    ):
        z[sl, 2:7] += v[idx * 5 : idx * 5 + 5]
    z[:, 9:] = -z[:, :5]
    a[8:18] += v[30:]
    return a


def evaluate(arg):
    i, w, ps = arg
    s = search.s
    out = []
    for p in ps:
        y, r = search.skills.evaluate(s, search.fn, p, "hop_stable", i, w)
        if "effect" not in r:
            out.append([600, 0, 1, 180, 0, 0, 0])
            continue
        th = angles(y)[0]
        a = s.trace
        free = (a[:, 15] == 0) & (th < 20) & (np.arange(len(y)) >= 50)
        feet = a[:, 17:19].min(1)
        air = search.skills.streak(free)
        lift = max(0, float(feet[free].max(initial=0)))
        rise = r["effect"]["rise"]
        cost = (
            0.72 * th.max()
            + 0.28 * th.mean()
            + 0.54 * th[-25:].max()
            + 30 * bool(r["hard"])
            + 10 * ("balance" in r["errors"])
        )
        cost += (
            min(10, 120 * np.linalg.norm(y[-1, :2]))
            + 0.09 * max(r["foot_force"] - 18, 0)
            + 0.2 * r["joint_speed"]
        )
        cost -= min(5, air) * 3 + min(0.015, lift) * 810 + min(0.019, rise) * 600
        win = r["success"] and air >= 2 and lift >= 0.005
        cost -= 28 * win
        out.append([cost, int(win), int(bool(r["hard"])), th.max(), air, lift, rise])
    return out


def run(out, jobs, gens, seed, start=None):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    p = template()
    if start:
        name, g = start.split("_")
        p = np.array(hist(name, int(g)))
    (root / "design.json").write_text(json.dumps(p.tolist()))
    center = np.zeros(40)
    if not start:
        center[5:10] = [-0.24, -0.43, -0.19, 0.05, -0.02]
    width = np.r_[
        np.outer(
            [0.28, 1.0, 1.0, 0.72, 0.38, 0.17], [0.148, 0.22, 0.124, 0.17, 0.22]
        ).ravel(),
        [0.14, 0.02, 0.12, 0.02, 0.18, 0.023, 0.10, 0.02, 0.23, 0.02],
    ]
    if start:
        width *= 0.34
    solver = Search(center, width, np.column_stack([-4 * width, 4 * width]), seed)
    t = time.monotonic()
    total = 0
    with (
        ProcessPoolExecutor(jobs, initializer=search.init) as pool,
        (root / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            m = 1 if g < 18 else 3 if g < 38 else 6 if g < 64 else 10
            if start:
                m = max(4, m)
            z = solver.propose(48)
            ps = np.array([params(p, v) for v in z])
            ids = [0] if m == 1 else list(range(545000 + g * 12, 545000 + g * 12 + m))
            worlds = ["nominal"] * m
            if g > 63:
                worlds[1] = ["LLegWeak", "RLegWeak", "warm10", "jitter"][g % 4]
            vals = np.array(
                list(
                    pool.map(
                        evaluate,
                        [
                            (i, w, part)
                            for i, w in zip(ids, worlds, strict=True)
                            for part in np.split(ps, 16)
                        ],
                    )
                )
            ).reshape(m, 48, -1)
            cost = vals[:, :, 0].mean(0) + 0.16 * vals[:, :, 0].max(0)
            solver.update(cost)
            total += 48 * m
            k = cost.argmin()
            r = {
                "skill": "hop_stable",
                "gen": g,
                "evals": total,
                "wins": int(vals[:, :, 1].sum()),
                "loss": float(cost[k]),
                "metrics": vals[:, k].mean(0).tolist(),
                "best": ps[k].tolist(),
                "seeds": ids,
                "worlds": worlds,
                "seconds": time.monotonic() - t,
            }
            f.write(json.dumps(r) + "\n")
            f.flush()
            if not g % 5:
                print(
                    g,
                    r["wins"],
                    np.round(r["metrics"], 3),
                    round(r["seconds"], 1),
                    flush=True,
                )


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:5]), *sys.argv[5:])
