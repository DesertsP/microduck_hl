"""Closed-chain leg targets with pitch and roll feedback, tuned on diverse machines."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import kinematics as ik
from . import move_search as search
from .simulator import deadline


def template(name):
    geom = ik.FootPose()
    if name == "idle_chest":
        p = ik.trajectory(name, (0, 0.093, 0, 0, 0, 0), geom)
        p[8:18] = [0, 0.03, 0, 0, 0, 0.068, 0.3, -0.04, -0.08, -0.05]
    elif name == "crouch":
        p = ik.trajectory(name, (0.032, 0, 0, 0, 0, 0.063), geom)
        p[8:18] = [-0.14, 0.065, 0.05, 0, 1.1, 0.11, 0.4, -0.05, -0.3, -0.12]
    elif name == "sitstand":
        p = ik.trajectory("crouch", (0.042, 0, 0, 0, 0, 0.043), geom)
        p[0] = 200
        p[5] = 1.0
        p[8:18] = [-0.14, 0.065, 0.05, 0, 1.1, 0.11, 0.4, -0.05, -0.3, -0.12]
        # Reach full depth before the seat verification window then rise on command.
        poses = p[64:].reshape(12, 14)
        poses[6:10] = poses[8:12].copy()
        poses[10:] = poses[9]
    else:
        raise KeyError(name)
    return p


def tune(p, v, name):
    a = p.copy()
    a[8:18] = v[:10]
    z = a[64:].reshape(-1, 14)
    n = len(z)
    for i in range(n):
        t = i + 1
        w = (
            min(1, t / 4, ((10 if name == "sitstand" else n) - t) / 4)
            if name != "idle_chest"
            else np.sin(6 * np.pi * t / n)
        )
        if name == "sitstand" and w < 0:
            w = 0
        z[i, :7] += v[10:17] * w
        z[i, 9:] = -z[i, :5]
    return a


def evaluate(arg):
    name, i, w, ps = arg
    s = search.s
    records = []
    for p in ps:
        y, r = search.skills.evaluate(s, search.fn, p, name, i, w)
        a = search.objective(name, y, r, s.trace)
        if len(y) > 200:
            a[0] += (
                0.3 * np.linalg.norm(y[-1, :2]) * 100.0
                + 0.08 * abs(r["yaw"])
                + 0.8 * max(r["joint_speed"] - 5, 0)
                + 3 * r["rms"]
            )
            if name == "idle_chest":
                pitch = np.arctan2(-s.trace[50:250, 23], s.trace[50:250, 24])
                amp = abs(np.fft.rfft(pitch)[3]) / 100
                a[0] += 300 * max(0.064 - amp, 0) + 120 * max(
                    0.12 - r["effect"]["range"] * 0.01745, 0
                )
        records.append(a)
    return records


def run(out, name, jobs, gens, seed):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    p = template(name)
    x = np.r_[p[8:18], np.zeros(7)]
    width = np.array(
        [
            0.22,
            0.025,
            0.21,
            0.02,
            0.31,
            0.028,
            0.16,
            0.021,
            0.30,
            0.04,
            0.018,
            0.021,
            0.035,
            0.04,
            0.036,
            0.06,
            0.065,
        ]
    )
    limit = np.tile([[-2.0, 2.0], [-0.16, 0.16]], (5, 1))
    limit = np.vstack([limit, np.tile([-0.13, 0.13], (7, 1))])
    solver = search.Search(x, width, limit, seed)
    (root / "design.json").write_text(json.dumps(p.tolist()))
    pop = 36
    total = 0
    t = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=search.init) as pool,
        (root / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            m = 6 if g < 20 else 10 if g < 41 else 16
            z = solver.propose(pop)
            z[-1] = x
            solver.z[-1] = 0.0
            ps = np.array([tune(p, v, name) for v in z])
            ids = list(range(540000 + g * 24, 540000 + g * 24 + m))
            worlds = ["nominal"] * m
            if g >= 20:
                for j in range(1, m, 3):
                    worlds[j] = [
                        "lowSagFloor",
                        "LLoadWeak",
                        "RLoadWeak",
                        "LLegWeak",
                        "RLegWeak",
                        "jitter",
                        "ankleMount+1",
                        "ankleMount-1",
                        "warm10",
                    ][(j + g) % 9]
            args = [
                (name, i, w, b)
                for i, w in zip(ids, worlds, strict=True)
                for b in np.split(ps, 12)
            ]
            vals = np.array(list(pool.map(evaluate, args))).reshape(m, pop, -1)
            loss = vals[:, :, 0].mean(0) + 0.17 * vals[:, :, 0].max(0)
            solver.update(loss)
            j = loss.argmin()
            total += len(ids) * pop
            r = {
                "gen": g,
                "skill": name,
                "best": ps[j].tolist(),
                "trim": z[j].tolist(),
                "loss": float(loss[j]),
                "metrics": vals[:, j].mean(0).tolist(),
                "wins": int(vals[:, :, 1].sum()),
                "evals": total,
                "seeds": ids,
                "worlds": worlds,
                "seconds": time.monotonic() - t,
            }
            f.write(json.dumps(r) + "\n")
            f.flush()
            if g % 5 == 0:
                print(
                    name,
                    g,
                    total,
                    np.round(r["metrics"][:5], 3),
                    r["wins"],
                    round(r["seconds"], 2),
                    flush=True,
                )


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:]))
