"""Independent seated-start qualification with a shared prelude and no state carry.
During the scored stand-up the candidate uses no teacher and never sees the label."""

import ctypes as ct
import hashlib
import json
import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import extra_panels, seating, skills
from .arena import Arena
from .simulator import Controller, deadline


def prefix():
    # A separate pure-code seat generator, used to establish a physical initial state.
    return ct.cast(seating.build(), Controller), seating.params("load3-2")


def evaluate(sim, pre, actor, seed, world):
    starter, a = pre
    fn, p, mode = actor
    fn = ct.cast(fn, Controller)
    timecode = 0

    @Controller
    def step(ptr, s, o, u):
        nonlocal timecode
        timecode += 1
        if timecode <= 150:
            return starter(a.ctypes.data, s, o, u)
        if timecode == 151:
            ct.memset(s, 0, 4096 * 8)
            if mode != "package":
                ct.cast(s, ct.POINTER(ct.c_double))[100] = 150.0
        return fn(ptr, s, o, u)

    x, _h = sim.prepare(seed, "sitstand", world)
    y = sim.run(step, x, p)
    signature = hashlib.sha256(y[:150].tobytes()).hexdigest()
    if len(y) < 350:
        return {
            "prefix": signature,
            "eligible": False,
            "success": False,
            "errors": ["truncated"],
            "hard": ["solver"],
        }
    tr = sim.trace
    th = skills.angles(y)[0]
    depth = float(y[35:50, 2].mean() - y[125:150, 2].max())
    support = int(np.count_nonzero(tr[125:150, 14] > 0.2))
    start = int(np.bitwise_or.reduce(y[:150, 15].astype(int)))
    valid = bool(
        start == 0
        and support >= 20
        and depth >= 0.035
        and th[125:150].max() < 35.0
        and th[:150].max() <= 45
    )
    bad = int(np.bitwise_or.reduce(y[150:, 15].astype(int)))
    hard = []
    if bad & 1:
        hard.append("limit")
    if bad & 30:
        hard.append("solver")
    if th[150:].max() > 45:
        hard.append("fall")
    if mode == "package" and sim.state[950]:
        hard.append("lockout")
    drift = float(np.linalg.norm(y[-25:, :2] - y[-26, :2], axis=1).max())
    errors = []
    if (
        drift > 0.015
        or th[-25:].max() >= 8
        or y[-25:, 7:9].min() < 0.2
        or tr[-25:, 14].max() >= 0.2
    ):
        errors.append("balance")
    if abs(y[-20:, 2].mean() - y[35:50, 2].mean()) > 0.012:
        errors.append("height")
    if not valid:
        errors.append("initial")
    return {
        "prefix": signature,
        "eligible": valid,
        "success": not (hard or errors),
        "hard": hard,
        "errors": errors,
        "depth": depth,
        "loaded": support,
        "tilt": float(th[150:].max()),
        "drift": drift,
        "jump": float(np.abs(np.diff(y[149:, 64:78], axis=0)).max()),
        "force": float(tr[150:, 12:15].max()),
        "over": int(np.count_nonzero(y[150:, 15].astype(int) & 1)),
    }


def init(group):
    global s, pre, act
    pre = prefix()
    s = Arena()
    fn = seating.build()
    act = {"ref": (skills.reference("sitstand", fn), skills.base("sitstand"), "ref")}
    for key in group.split(","):
        act[key] = (fn, seating.params(key), "development")


def one(arg):
    i, w = arg
    rows = []
    for label, actor in act.items():
        r = evaluate(s, pre, actor, i, w)
        r.update(seed=i, world=w, label=label, skill="from_seated", profile="export")
        rows.append(r)
    if len({r["prefix"] for r in rows}) != 1:
        raise ValueError("seated prelude mismatch")
    return rows


def run(out, labels, first, n, jobs):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    t = time.monotonic()
    tasks = [
        (i, w)
        for i in range(first, first + n)
        for w in [
            "nominal",
            [
                "LLegWeak",
                "RLegWeak",
                "lowSagFloor",
                "jitter",
                "warm10",
                "ankleMount+1",
                "ankleMount-1",
            ][i % 7],
        ]
    ]
    rows = []
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(labels,)) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for j, b in enumerate(pool.map(one, tasks)):
            rows.extend(b)
            for r in b:
                f.write(json.dumps(r) + "\n")
            if (j + 1) % 128 == 0:
                deadline()
                print(j + 1, len(tasks), round(time.monotonic() - t, 1), flush=True)
                f.flush()
    summary = extra_panels.panel.summarize(rows)
    (root / "summary.json").write_text(json.dumps(summary, indent=1))


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:]))
