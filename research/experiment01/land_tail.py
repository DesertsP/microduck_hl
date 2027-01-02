"""Improve recumbent recovery on unseen asymmetric and hot actuators.
Counterexamples mined from the current generation never reach the controller."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import balance_rise as br
from .simulator import deadline


def scenario(task):
    i, w, settled, ps = task
    out = []
    for p in ps:
        n = int(p[0] + p[1] * p[2] + 140)
        x, h = br.sim.pose(i, "back", n, w, settled=settled)
        y = br.sim.run(br.fn, x, p)
        a = br.up.measure(y, h, p)
        if a[0] < 300:
            t = int(p[0] + p[1] * p[2])
            tilt = br.up.angles(y)[0]
            transient = tilt[t + 20 : t + 65]
            a[0] += (
                0.20 * transient.mean()
                + 0.15 * transient.max()
                + 0.2 * a[5]
                + 0.08 * a[6]
                + 0.11 * max(0, y[t:, 7:9].max() - 12)
            )
        out.append(a)
    return out


def run(out, key, first, jobs, gens, seed):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    base = br.load(key)
    idx = np.r_[120:160, 64:104, 3, 4]
    limits = np.vstack(
        [
            np.tile([-2.4, 2.4], (40, 1)),
            np.tile(br.up.LIMITS, (5, 1)),
            [11, 34],
            [0.13, 0.19],
        ]
    )
    scale = np.r_[
        np.full(40, 0.045),
        np.tile([0.008, 0.007, 0.026, 0.019, 0.022, 0.021, 0.027, 0.032], 5),
        1.3,
        0.005,
    ]
    baseline = base[idx]
    limits[:, 0] = np.minimum(limits[:, 0], baseline)
    limits[:, 1] = np.maximum(limits[:, 1], baseline)
    opt = br.Search(baseline, scale, limits, seed)
    (root / "design.json").write_text(
        json.dumps(
            {
                "source": key,
                "first": first,
                "seed": seed,
                "indices": idx.tolist(),
                "width": scale.tolist(),
                "start": base.tolist(),
            }
        )
    )
    worlds = [
        "mixedFault",
        "LLegHot20",
        "lowSagFloor",
        "RLegHot20",
        "nominal",
        "warm20",
        "nominal",
        "LKneeWeak",
        "RKneeWeak",
        "nominal",
        "jitter",
        "ankleMount-1",
        "ankleMount+1",
        "RLoadWeak",
        "LLoadWeak",
        "nominal",
    ]
    difficult = []
    start = time.monotonic()
    total = 0
    with (
        ProcessPoolExecutor(jobs, initializer=br.init) as pool,
        (root / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            n = 16 if g < 44 else 24 if g < 78 else 32
            pop = 36
            vs = opt.propose(pop)
            vs[-1] = baseline
            opt.z[-1] = 0
            z = np.tile(base, (pop, 1))
            z[:, idx] = vs
            samples = [
                (
                    first + g * 36 + j,
                    worlds[(j + 5 * g) % len(worlds)],
                    (g + 3 * j) % 5 != 0,
                )
                for j in range(n)
            ]
            if len(difficult) > 3:
                samples += [
                    difficult[j]
                    for j in opt.rng.choice(len(difficult), 4, replace=False)
                ]
            args = [(*case, b) for case in samples for b in np.split(z, 9)]
            a = np.array(list(pool.map(scenario, args))).reshape(len(samples), pop, -1)
            cost = a[:, :, 0]
            relative = np.clip(cost - cost[:, -1:], -65, 85)
            loss = (
                0.65 * relative.mean(0)
                + 0.35 * cost.mean(0)
                + 0.08 * np.percentile(cost, 91, axis=0)
            )
            opt.update(loss)
            k = loss.argmin()
            difficult = (
                difficult + [samples[j] for j in np.argsort(cost[:n, k])[-2:]]
            )[-48:]
            total += len(samples) * pop
            row = {
                "gen": g,
                "evals": total,
                "seeds": [i for i, w, s in samples],
                "worlds": [w for i, w, s in samples],
                "settled": [s for i, w, s in samples],
                "wins": int(a[:, :, 1].sum()),
                "metrics": a[:, k].mean(0).tolist(),
                "parent": a[:, -1].mean(0).tolist(),
                "best": z[k].tolist(),
                "loss": float(loss[k]),
                "seconds": time.monotonic() - start,
            }
            f.write(json.dumps(row) + "\n")
            f.flush()
            np.savez(root / f"g{g}.npz", params=z, measure=a, loss=loss)
            if g % 5 == 0:
                print(
                    g,
                    total,
                    row["wins"],
                    np.round(row["metrics"][:5], 2),
                    round(row["seconds"], 1),
                    flush=True,
                )


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:]))
