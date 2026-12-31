"""Robust kick search from a regular stance AND after physically sitting and rising.
No entry label or ball information enters the controller. Preserve the 25-tick motion."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys, json, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
from . import ball_follow as b, kick_exit as exit, place
from .evolve import Search
from .simulator import deadline


def init(folder):
    exit.init(folder, "0")
    global base
    base = {k: b.load(k, "ball01_84") for k in ("kick_left", "kick_right")}


def make(name, v, p):
    a = b.make(name, v[:78], p)
    a[2], a[7] = v[78:80]
    return a


def load(name, label):
    d, g = label.split("_")
    return make(name, np.array(place.hist(d, int(g))), b.load(name, "ball01_84"))


def trial(job):
    i, prior, ball, name, w, vs = job
    slot = 5 if name == "kick_left" else 6
    at = int(exit.packet[int(exit.packet[5]) + slot - 1])
    out = []
    for v in vs:
        a = make(name, v, base[name])
        assert a[31] == 134
        exit.packet[at : at + 134] = a[:134]
        (r,) = exit.trial((i, prior, ball, name, w))
        if r["ticks"] < prior + 70:
            out.append([230, 0, 1, 0, 0, 0, 0])
            continue
        lost = not r["success"]
        loss = (
            46 * lost
            + 22 * bool(r["hard"])
            + 0.82 * r["transfer"]
            + 0.20 * r["peak"]
            + 60 * max(0, r["jump"] - 0.29)
        )
        if ball and prior == 0:
            loss += (
                36 * (not r["effective"])
                + 0.23 * abs(r["angle"])
                + 55 * max(0, 0.55 - r["speed"])
                - 6 * min(0.9, r["speed"])
            )
        elif ball and r["first_hit"] and r["first_hit"] >= prior + 50:
            loss += 0.08 * abs(r["angle"]) + 15 * max(0, 0.35 - r["speed"])
        out.append(
            [
                loss,
                int(not lost),
                int(bool(r["hard"])),
                r["transfer"],
                int(r["effective"]),
                r["speed"],
                abs(r["angle"]),
            ]
        )
    return out


def run(out, folder, first, jobs, gens, seed):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    v = np.r_[place.hist("ball01", 84), 21.0, 11.0]
    sd = np.r_[
        np.tile(
            [
                0.011,
                0.018,
                0.038,
                0.046,
                0.029,
                0.024,
                0.018,
                0.014,
                0.018,
                0.028,
                0.03,
                0.023,
            ],
            4,
        ),
        np.tile([0.068, 0.011], 5),
        0.011,
        1.6,
        0.06,
        np.full(12, 0.014),
        0.0028,
        0.063,
        1.0,
        0.054,
        0.78,
        8.0,
        4.0,
    ]
    bounds = np.column_stack([v - 3.3 * sd, v + 3.3 * sd])
    bounds[58:61] = [[0.235, 0.319], [4, 30], [0, 1]]
    bounds[73:] = [
        [0, 0.018],
        [0.45, 1],
        [2, 13],
        [0.22, 0.7],
        [7.0, 15.0],
        [1.0, 58.0],
        [3.0, 24.0],
    ]
    pop = Search(v, sd, bounds, seed)
    t = time.monotonic()
    count = 0
    bad = []
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(folder,)) as pool,
        (root / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            ps = pop.propose(24)
            ps[-1] = v
            pop.z[-1] = 0.0
            n = 8 if g < 26 else 12 if g < 54 else 16
            cases = []
            for j in range(n):
                i = first + g * 24 + j
                name = "kick_left" if (g + j + j // 4) % 2 else "kick_right"
                prior = (350 if g < 45 or j % 4 == 2 else 650) if j % 4 >= 2 else 0
                w = (
                    [
                        "lowSagFloor",
                        "jitter",
                        "ankleMount-1",
                        "RLegWeak",
                        "LLegWeak",
                        "warm10",
                    ][(g + j) % 6]
                    if g > 28 and j % 7 == 0
                    else "nominal"
                )
                cases.append((i, prior, prior == 0 or bool(g % 2), name, w))
            if len(bad) > 6:
                cases.extend(
                    [bad[k] for k in pop.rng.choice(len(bad), 2, replace=False)]
                )
            a = np.array(
                list(
                    pool.map(
                        trial, [(*case, vv) for case in cases for vv in np.split(ps, 8)]
                    )
                )
            ).reshape(len(cases), 24, -1)
            costs = a[:, :, 0]
            loss = (
                costs.mean(0)
                + 0.13 * costs.max(0)
                + 0.23 * np.percentile(costs, 85, axis=0)
            )
            k = loss.argmin()
            pop.update(loss)
            bad = (bad + [cases[q] for q in np.argsort(costs[:n, k])[-2:]])[-40:]
            count += len(cases) * 24
            r = dict(
                gen=g,
                skill="kick_left",
                evals=count,
                loss=float(loss[k]),
                best=ps[k].tolist(),
                cases=cases,
                metrics=a[:, k].mean(0).tolist(),
                seconds=time.monotonic() - t,
            )
            f.write(json.dumps(r) + "\n")
            f.flush()
            if g % 5 == 0:
                print(
                    g,
                    count,
                    np.round(r["metrics"], 2),
                    round(r["seconds"], 1),
                    flush=True,
                )


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:]))
