"""Mirrored ball placement and transfer. Evaluate directions and forces on both sides."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import catch, place, skills
from .evolve import Search
from .simulator import deadline


def init():
    global sim, f, packed
    sim = catch.panel.Arena()
    f = catch.build()
    packed = {n: catch.params(n, "place01_80:8:4") for n in ("kick_left", "kick_right")}


def make(name, v, p):
    a = place.params(name, v[:73])
    p[: len(a)] = a
    p[24:28] = v[73:77]
    p[30:32] = v[77], len(a)
    return p


def load(name, key):
    d, g = key.split("_")
    return make(
        name, np.array(place.hist(d, int(g))), catch.params(name, "place01_80:8:4")
    )


def measure(arg):
    i, name, w, vs = arg
    out = []
    for v in vs:
        p = make(name, v, packed[name])
        y, r = skills.evaluate(sim, f, p, name, i, w)
        if "effect" not in r:
            out.append([800, 0, 1, 0, 0, 0, 0])
            continue
        e = r["effect"]
        th = skills.angles(y)[0]
        late = th[77:].max()
        loss = 42 * bool(r["hard"]) + 11 * len(r["errors"]) - 9 * r["success"]
        loss += (
            0.39 * min(40, th.max())
            + 0.53 * min(45, late)
            + 0.2 * r["foot_force"]
            + 0.12 * r["joint_speed"]
            + 0.11 * abs(r["yaw"])
        )
        loss += 0.19 * abs(e["direction"]) + 0.13 * max(0, abs(e["direction"]) - 15)
        loss += (
            34 * max(0, 0.57 - e["speed"])
            + 55 * max(0, 0.17 - e["travel"])
            - 6 * min(1, e["speed"])
            + 55 * max(0, r["jump"] - 0.28)
        )
        out.append(
            [
                loss,
                int(r["success"]),
                int(bool(r["hard"])),
                e["speed"],
                abs(e["direction"]),
                th.max(),
                late,
            ]
        )
    return out


def run(out, first, jobs, gens, seed):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    b = np.r_[place.hist("place01", 80), 0.008, 0.65, 6.0, 0.46, 11.0]
    sd = np.r_[
        np.tile(
            [
                0.018,
                0.018,
                0.065,
                0.064,
                0.046,
                0.03,
                0.03,
                0.016,
                0.018,
                0.042,
                0.05,
                0.037,
            ],
            4,
        ),
        np.tile([0.086, 0.012], 5),
        0.012,
        1.8,
        0.065,
        np.full(12, 0.016),
        0.004,
        0.114,
        1.4,
        0.09,
        1.0,
    ]
    bounds = np.column_stack([b - 3 * sd, b + 3 * sd])
    bounds[58:61] = [[0.225, 0.32], [4, 30], [0, 1]]
    bounds[73:] = [[0, 0.018], [0.35, 1], [2, 11], [0.22, 0.7], [8, 15]]
    pop = Search(b, sd, bounds, seed)
    t = time.monotonic()
    count = 0
    hard = []
    with (
        ProcessPoolExecutor(jobs, initializer=init) as pool,
        (root / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            vs = pop.propose(32)
            vs[-1] = b
            pop.z[-1] = 0
            n = 8 if g < 30 else 12 if g < 63 else 16
            w = [
                "jitter",
                "lowSagFloor",
                "warm10",
                "LLegWeak",
                "RLegWeak",
                "LLoadWeak",
                "RLoadWeak",
                "ankleMount+1",
                "ankleMount-1",
            ]
            cases = [
                (
                    first + 24 * g + i,
                    "kick_left" if (i + i // 4 + g) % 2 == 0 else "kick_right",
                    w[(i + g) % len(w)] if i % 5 == 0 and g > 15 else "nominal",
                )
                for i in range(n)
            ]
            if len(hard) > 6:
                cases += [hard[j] for j in pop.rng.choice(len(hard), 4, replace=False)]
            a = np.array(
                list(
                    pool.map(
                        measure, [(*case, v) for case in cases for v in np.split(vs, 8)]
                    )
                )
            ).reshape(len(cases), 32, -1)
            loss = (
                a[:, :, 0].mean(0)
                + 0.11 * a[:, :, 0].max(0)
                + 0.15 * np.percentile(a[:, :, 0], 86, axis=0)
            )
            pop.update(loss)
            k = loss.argmin()
            hard = (hard + [cases[j] for j in np.argsort(a[:n, k, 0])[-2:]])[-44:]
            count += 32 * len(cases)
            row = {
                "gen": g,
                "skill": "kick_left",
                "evals": count,
                "loss": float(loss[k]),
                "cases": cases,
                "best": vs[k].tolist(),
                "metrics": a[:, k].mean(0).tolist(),
                "wins": int(a[:, :, 1].sum()),
                "seconds": time.monotonic() - t,
            }
            f.write(json.dumps(row) + "\n")
            f.flush()
            if g % 5 == 0:
                print(
                    g,
                    count,
                    row["wins"],
                    np.round(row["metrics"], 2),
                    round(row["seconds"], 1),
                    flush=True,
                )


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:]))
