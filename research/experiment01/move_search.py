"""World-in-loop optimization of compact, variable-action key poses."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import moves, skills
from .arena import Arena
from .evolve import Search
from .panel import hist
from .score import angles
from .simulator import deadline


def init():
    global s, fn
    s = Arena()
    fn = skills.build()


def objective(name, y, r, tr):
    if "effect" not in r:
        return [700, 0, 1, 180, 0, 0, 0]
    tilt, _ = angles(y)
    e = r["effect"]
    n = skills.DURATION[name]
    peak = r["tilt"]
    slice(50, 50 + n)
    final = tilt[-30:].mean()
    pose = tilt[50:].mean()
    upright = np.mean((tilt[50:] < 20) & (y[50:, 2] > 0.06))
    reward = 0
    task = 0
    if name == "sitstand":
        task = 1000 * max(0.047 - e["seat"], 0) + 0.36 * e["seat_tilt"]
        task += 350 * abs(y[190:240, 2].mean() - 0.117)
        reward = e["seat"]
    elif name == "crouch":
        task = 900 * max(0.036 - e["depth"], 0) + 0.45 * max(38 - e["sustained"], 0)
        reward = e["depth"]
    elif name == "idle_chest":
        task = 3.4 * max(8 - e["range"], 0) + 9 * max(3 - e["cycles"], 0)
        reward = e["range"]
    elif name == "ground_pick":
        task = 230 * e["miss"] + 240 * max(e["beak_z"] - 0.038, 0)
        task += 0.15 * tilt[160:195].mean()
        task += 6 * (
            1
            - np.mean((tr[50:190, 8] < 0.045) & (tr[50:190, 6] - y[50:190, 0] > 0.055))
        )
        reward = e["beak_z"]
    elif name.startswith("kick"):
        side = int(name == "kick_right")
        travel = np.max(tr[50:80, 19 + side] - tr[49, 19 + side])
        effort = min(e["speed"], 1.45)
        task = (
            20 * (not e["hit"])
            + 20 * max(0.55 - effort, 0)
            - 6 * effort
            + min(50, 0.26 * abs(e["direction"]))
        )
        task += 700 * max(0.029 - travel, 0) + 0.08 * abs(r["yaw"])
        reward = e["speed"]
    elif name == "hop_stable":
        task = (
            900 * max(0.01 - e["clearance"], 0)
            + 8 * max(3 - e["air"], 0)
            + 900 * max(0.019 - e["rise"], 0)
        )
        task -= min(5, e["air"]) + 100 * min(0.02, e["clearance"])
        reward = e["clearance"]
    elif name == "roulade":
        task = (
            0.29 * abs(360 - e["roll"])
            + 0.075 * abs(360 - e["gyro"])
            + 0.12 * (180 - peak)
        )
        task += 0.24 * tilt[99:118].mean()
        reward = e["roll"]
    if name not in ("roulade", "ground_pick"):
        task += 0.40 * pose + 0.21 * peak + 8 * (1 - upright)
    if name == "ground_pick":
        task += 0.17 * peak + 0.1 * pose
    landing = 0.48 * final + 0.25 * r["end_tilt"] + min(7, 300 * r["drift"])
    cost = (
        task
        + landing
        + 3 * r["jump"]
        + 0.05 * r["joint_speed"]
        + 0.034 * max(0, r["body_force"] - 24)
        + 0.016 * max(0, r["foot_force"] - 22)
        + 2 * r["rms"]
    )
    cost += 14 * bool(r["hard"]) + 6 * len(r["errors"]) - 22 * r["success"]
    return [
        cost,
        int(r["success"]),
        int(bool(r["hard"])),
        peak,
        reward,
        r["body_force"],
        r["foot_force"],
    ]


def compute(arg):
    name, i, world, vecs = arg
    records = []
    for v in vecs:
        p = moves.params(name, v)
        y, r = skills.evaluate(s, fn, p, name, i, world)
        records.append(objective(name, y, r, s.trace))
    return records


def run(out, name, jobs, gens, seed, start=None):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    center, scale, limits = moves.design(name)
    if start:
        k, g = start.split("_")
        center = np.array(hist(k, int(g)))
        scale *= 0.21
    elif name == "idle_chest":
        scale *= 0.38
    elif name == "roulade":
        scale *= 2.0
    solver = Search(center, scale, limits, seed)
    total = 0
    t = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init) as pool,
        (root / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            pop = 48
            z = solver.propose(pop)
            m = 1 if g < 21 else 3 if g < 40 else 5 if g < 58 else 8 if g < 80 else 14
            if start:
                m = max(m, 4)
            ids = [0] if m == 1 else list(range(515000 + g * 16, 515000 + g * 16 + m))
            worlds = ["nominal"] * len(ids)
            if g >= 58 or start:
                cases = [
                    "LLegWeak",
                    "RLegWeak",
                    "ankleMount+1",
                    "ankleMount-1",
                    "lowSagFloor",
                    "warm10",
                    "LLoadWeak",
                    "RLoadWeak",
                    "jitter",
                    "LKneeWeak",
                    "RKneeWeak",
                ]
                for j in range(2, len(ids), 4):
                    worlds[j] = cases[(g + j) % len(cases)]
            tasks = [
                (name, i, w, vs)
                for i, w in zip(ids, worlds, strict=True)
                for vs in np.split(z, 16)
            ]
            results = np.array(list(pool.map(compute, tasks))).reshape(
                len(ids), pop, -1
            )
            loss = results[:, :, 0].mean(0) + 0.15 * results[:, :, 0].max(0)
            solver.update(loss)
            total += len(ids) * pop
            j = loss.argmin()
            r = {
                "skill": name,
                "gen": g,
                "evals": total,
                "loss": float(loss[j]),
                "metrics": results[:, j].mean(0).tolist(),
                "wins": int(results[:, :, 1].sum()),
                "seeds": ids,
                "worlds": worlds,
                "seconds": time.monotonic() - t,
                "best": z[j].tolist(),
            }
            f.write(json.dumps(r) + "\n")
            f.flush()
            np.savez(root / f"g{g}.npz", params=z, measure=results, loss=loss)
            if not g % 5:
                print(
                    name,
                    g,
                    total,
                    r["wins"],
                    np.round(r["metrics"][:5], 3),
                    round(r["seconds"], 1),
                    flush=True,
                )


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:6]), *sys.argv[6:])
