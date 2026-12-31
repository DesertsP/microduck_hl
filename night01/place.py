"""Mirrored kick refinement with explicit scoring of the recovery after impact."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import move_search as m
from . import moves, skills
from .evolve import Search
from .panel import hist
from .score import angles
from .simulator import deadline


def params(name, v):
    p = moves.params(name, v[:58])
    p[3], p[6], p[18] = v[58:61]
    z = p[64:].reshape(-1, 14)
    z[-1, :7] += v[61:68]
    z[-1, 9:] += v[68:73]
    return p


def evaluate(arg):
    i, name, w, vs = arg
    out = []
    for v in vs:
        p = params(name, v)
        y, d = skills.evaluate(m.s, m.fn, p, name, i, w)
        if "effect" not in d:
            out.append([600, 0, 1, 180, 0, 0, 0])
            continue
        e = d["effect"]
        th = angles(y)[0]
        after = th[77:130]
        cost = 15 * len(d["errors"]) + 33 * bool(d["hard"]) - 11 * d["success"]
        cost += (
            0.32 * min(40, th.max())
            + 0.65 * min(40, after.max())
            + 0.31 * min(40, after.mean())
            + 0.3 * min(30, d["end_tilt"])
        )
        cost += (
            0.18 * abs(e["direction"]) + 0.1 * abs(d["yaw"]) - 5 * min(0.9, e["speed"])
        )
        cost += (
            17 * (not e["hit"])
            + 33 * max(0.42 - e["speed"], 0)
            + 0.1 * d["joint_speed"]
            + 0.12 * d["foot_force"]
        )
        cost += min(12, 110 * np.linalg.norm(y[-1, :2])) + 0.5 * min(
            22, max(d["jump"] - 0.17, 0) * 45
        )
        out.append(
            [
                cost,
                int(d["success"]),
                int(bool(d["hard"])),
                th.max(),
                e["speed"],
                abs(e["direction"]),
                after.max(),
            ]
        )
    return out


def run(out, jobs, gens, seed, pre="kickL01_60"):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    _, sd, _ = moves.design("kick_left")
    d, g = pre.split("_")
    z = np.array(hist(d, int(g)))
    if len(z) == 58:
        z = np.r_[z, 0.285, 18.0, 0.65, np.zeros(12)]
    width = np.r_[
        sd[:48] * 0.19,
        np.tile([0.145, 0.017], 5),
        0.014,
        3.0,
        0.115,
        np.full(12, 0.038),
    ]
    lim = np.column_stack([z - 3 * width, z + 3 * width])
    lim[58:61] = [[0.20, 0.33], [4, 30], [0, 1]]
    pop = Search(z, width, lim, seed)
    t = time.monotonic()
    count = 0
    history = []
    with (
        ProcessPoolExecutor(jobs, initializer=m.init) as pool,
        (root / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            vs = pop.propose(32)
            n = 8 if g < 25 else 12 if g < 54 else 16
            ids = list(range(602000 + 32 * g, 602000 + 32 * g + n))
            if len(history) > 3:
                ids += list(map(int, pop.rng.choice(history, 3, replace=False)))
            cases = []
            for j, i in enumerate(ids):
                side = "kick_left" if (i // 4 + g + j) % 2 == 0 else "kick_right"
                w = "nominal"
                if g > 12 and j < n and j % 4 == 0:
                    w = [
                        "LLegWeak",
                        "RLegWeak",
                        "warm10",
                        "lowSagFloor",
                        "jitter",
                        "ankleMount+1",
                        "ankleMount-1",
                    ][(g + j) % 7]
                cases.append((i, side, w))
            a = np.array(
                list(
                    pool.map(
                        evaluate,
                        [(i, d, w, b) for i, d, w in cases for b in np.split(vs, 8)],
                    )
                )
            ).reshape(len(ids), 32, -1)
            loss = a[:, :, 0].mean(0) + 0.16 * a[:, :, 0].max(0)
            k = loss.argmin()
            pop.update(loss)
            history = (history + [ids[a[:n, k, 0].argmax()]])[-24:]
            count += 32 * len(ids)
            row = {
                "gen": g,
                "skill": "kick_left",
                "evals": count,
                "loss": float(loss[k]),
                "wins": int(a[:, :, 1].sum()),
                "best": vs[k].tolist(),
                "metrics": a[:, k].mean(0).tolist(),
                "cases": cases,
                "seconds": time.monotonic() - t,
            }
            f.write(json.dumps(row) + "\n")
            f.flush()
            if g % 5 == 0:
                print(
                    g,
                    count,
                    row["wins"],
                    np.round(row["metrics"], 3),
                    round(row["seconds"], 2),
                    flush=True,
                )


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:5]), *sys.argv[5:])
