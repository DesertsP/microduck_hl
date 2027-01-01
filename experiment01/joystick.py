"""Continuous development-only sequences with varied dwell time and stops.
All transition failures count, including failures after successful segments.
"""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import combined_tune, omni, rescue_tune, seven, unified
from .drive_engine import Bench
from .drives import cases, configure
from .score import angles, support, switches
from .simulator import deadline, inputs


def trace(seed, style):
    r = np.random.default_rng([seed, 67741])
    sign = 1 if r.random() < 0.5 else -1
    slow = float(r.choice([0.08, 0.10, 0.12]))
    if style == "reverse":
        commands = [
            (-slow, 0, 0),
            None,
            (-0.16, 0.09 * sign, -0.65 * sign),
            (0.16, 0, 0),
            (-0.16, 0, 0),
            None,
            (-0.18, 0, 0),
        ]
    elif style == "axes":
        commands = [
            (0, sign * slow, 0),
            (0, -sign * 0.16, 0),
            None,
            (0, 0, sign * 0.65),
            (0, 0, -sign * 1.2),
            None,
            (0, sign * 0.14, 0),
        ]
    elif style == "rapid":
        commands = [
            (0.20, 0, 0),
            (0.14, 0.10 * sign, 0.85 * sign),
            (0, 0, -sign),
            (-0.14, -0.12 * sign, 0.65 * sign),
            (0.18, 0, 0),
            None,
            (0, 0.16 * sign, 0),
            (0, -0.16 * sign, 0),
            (0, 0, sign),
        ]
    elif style == "broad":
        commands = [
            (0.298, 0, 0),
            (0.23, 0.15 * sign, 1.2 * sign),
            None,
            (-0.2, 0, 0),
            (-0.2, -0.15 * sign, -1.2 * sign),
            (0, 0, 1.6 * sign),
        ]
    else:
        raise KeyError(style)
    seg = []
    j = 50
    for cmd in commands:
        d = int(
            r.integers(102, 151)
            if cmd is None
            else r.integers(64, 112)
            if style == "rapid"
            else r.integers(135, 217)
        )
        if cmd is not None:
            seg.append((j, j + d, cmd))
        j += d
    x, _ = inputs(seed, j + 100, 0.0)
    for a, b, c in seg:
        x[a:b, :3] = c
    return x, seg


def results(y, segments):
    m = omni.assess_motion(y, segments)
    feet = support(y)
    for k, row in enumerate(m["segments"]):
        a, b, c = segments[k]
        row["cmd"] = c
        row["frames"] = b - a
        if k + 1 < len(segments) and b < segments[k + 1][0]:
            stop = segments[k + 1][0]
            if len(y) < stop:
                continue
            d = float(np.linalg.norm(y[b:stop, :2] - y[b - 1, :2], axis=1).max())
            row["stop"] = d
            if d > 0.05:
                m["errors"].append("brake")
            if np.any(y[stop - 25 : stop, 7:9] < 0.2):
                m["errors"].append("both_feet")
            if (
                np.linalg.norm(y[stop - 25 : stop, :2] - y[stop - 26, :2], axis=1).max()
                > 0.01
            ):
                m["errors"].append("settle")
    m["errors"] = sorted(set(m["errors"]))
    m["success"] = not (m["errors"] or m["hard"])
    m["phase"] = next(
        (j for j, (a, b, c) in enumerate(segments) if a <= len(y) - 1 < b), -1
    )
    a, b, _ = segments[0]
    m["initial_transfers"] = switches(feet[a : min(b, a + 50)])
    m["first10"] = next(iter(np.flatnonzero(angles(y)[0] >= 10).tolist()), None)
    return m


def designs(group):
    if group == "start":
        out = {
            "onnx": ("onnx", None),
            "runtime": ("onnx", None),
            "prev": (unified.build(), seven.baseline()),
        }
        f = rescue_tune.build()
        for k in (8, 11):
            for j, (mode, g, q, w) in enumerate(
                [
                    (-1, 0, 0, 0),
                    (-1, 0.008, 0.003, 1),
                    (7, 0.008, 0.003, 1),
                    (7, 0.012, 0, 0.36),
                ]
            ):
                out[f"{k}_{j}"] = f, combined_tune.candidate(k, mode, g, q, w)
        return out
    from .motion_tune import designs as custom

    return custom(group)


def init(group):
    global sim, actor, worlds
    sim = Bench()
    actor = designs(group)
    worlds = cases()


def run_one(t):
    i, d, world = t
    x, seg = trace(i, d)
    out = []
    for label, (f, p) in actor.items():
        configure(sim, i, worlds[world], len(x))
        if label == "runtime":
            sim.c.head, sim.c.legs = 0.5, 0.7
        y = sim.run(f, x, p)
        m = results(y, seg)
        m.update(
            seed=i,
            style=d,
            world=world,
            policy=label,
            imu=int(sim.c.imu_lag),
            lag=int(sim.c.lag),
            triggers=sim.state[611:621].tolist(),
        )
        out.append(m)
    return out


def run(out, group, first, n, jobs, *specs):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    start = time.monotonic()
    steps = [
        (i, d, world)
        for i in range(first, first + n)
        for world in specs
        for d in ("reverse", "axes", "rapid", "broad")
    ]
    agg = defaultdict(Counter)
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(group,)) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for j, rows in enumerate(pool.map(run_one, steps)):
            for r in rows:
                k = "/".join(r[v] for v in ["policy", "world", "style"])
                agg[k].update(
                    [
                        "n",
                        *(["pass"] if r["success"] else []),
                        *(["hard"] if r["hard"] else []),
                        *r["errors"],
                        *r["hard"],
                    ]
                )
                f.write(json.dumps(r) + "\n")
            if (j + 1) % 32 == 0:
                deadline()
                f.flush()
                print(j + 1, len(steps), round(time.monotonic() - start, 1), flush=True)
    (root / "summary.json").write_text(json.dumps(agg, indent=1))


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:6]), *sys.argv[6:])
