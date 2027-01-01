"""Search velocity and heading feedback trade-offs. Does not use any formal seeds."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import ctypes as ct
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .options import poly
from .panel import hist, report
from .program import compile_program
from .revision import grade
from .score import assess
from .simulator import Sim, deadline, inputs


def make(
    model="sen11",
    coef="0-0.01",
    root="runs/nav01",
    standing=("hold01", 30),
    braking=("brake01", 40),
    beta=1.0,
):
    p = poly(coef, model, root=root)
    if standing:
        pose = hist(*standing)
        p[10] = 2 if len(pose) == 27 else 1
        p[64:96] = 0
        p[64 : 64 + len(pose)] = pose
    if braking:
        p[18] = 1.0
        p[19:53] = np.array(hist(*braking)) * beta
    p[4] = 4.0
    p[12:18] = [1, 1, 5, 7, 0.019, 0.023]
    return p


def candidates(group):
    if group == "speed":
        out = {}
        for j, model in enumerate(["sen11", "sen6"]):
            for i, speed in enumerate([0.0, 0.035, 0.07, 0.105]):
                for k, (a, b) in enumerate([(0.0, 0.0), (1.8, 0.28)]):
                    p = make(model=model)
                    p[53:56] = speed, a, b
                    out[f"m{j}-v{i}-s{k}"] = p
        return out
    if group == "brake":
        out = {}
        for k in [None, 14, 30, 48, 64, 75, 86, 99, 110, 117]:
            for strength in [1.0] if k is None else [0.75, 1.0]:
                brake = ("brake01", k) if k is not None else None
                p = make(braking=brake, beta=strength)
                out[f"b{k}-{strength}"] = p
        return out
    if group == "hold":
        return {
            f"h{g}": make(standing=("hold01", g))
            for g in [10, 20, 35, 45, 55, 65, 75, 80, 85, 90, 95, 99, 102, 106, 111]
        }
    from .rounds import designs

    return designs(group)


def init(group):
    global s, ctrl, cfg
    s = Sim()
    ctrl = ct.CDLL(str(compile_program())).control
    cfg = candidates(group)


def evaluate(arg):
    key, task, vx, i = arg
    x, stops = inputs(i, task, vx)
    s.reset(i, i % 4)
    y = s.run(ctrl, x, cfg[key], stopx=10 if task == "long" else 0)
    info = assess(y, task, stops)
    if task == "cycle":
        info["brakes"] = [
            [
                int((y[j - 1, 7:9] >= 0.2).sum()),
                float(np.linalg.norm(y[j : j + 100, :2] - y[j - 1, :2], axis=1).max()),
            ]
            for _, j, t, _ in stops
            if len(y) >= t
        ]
    return dict(name=key, seed=i, vx=vx, task=task, **info)


def run(out, group, task, first, n, jobs):
    base = Path("runs") / out
    base.mkdir(exist_ok=False)
    t = time.monotonic()
    cfg = candidates(group)
    meta = {name: p[:96].tolist() for name, p in cfg.items()}
    (base / "params.json").write_text(json.dumps(meta, indent=1))
    speeds = [0.0] if task in ("stand", "cycle") else [0.16, 0.2]
    args = [
        (key, task, vx, i)
        for i in range(first, first + n)
        for vx in speeds
        for key in cfg
    ]
    rows = []
    print(len(args), flush=True)
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(group,)) as pool,
        (base / "stats.jsonl").open("x") as f,
    ):
        for j, r in enumerate(pool.map(evaluate, args)):
            rows.append(r)
            f.write(json.dumps(r) + "\n")
            if (j + 1) % 256 == 0:
                deadline()
                print(j + 1, round(time.monotonic() - t, 2), flush=True)
                f.flush()
    (base / "summary.json").write_text(
        json.dumps(report([grade(r) for r in rows]), indent=1)
    )
    if task == "long":
        (base / "advanced.json").write_text(json.dumps(report(rows), indent=1))
    print("done", len(rows), time.monotonic() - t, flush=True)


if __name__ == "__main__":
    # The user promoted failure reproduction while this next job was queued.
    # Only the named first development dispatch includes a preceding panel.
    if sys.argv[1] == "speed01" and not Path("runs/cases01").exists():
        from .failure import run as counterexamples

        counterexamples("cases01", int(sys.argv[6]))
    run(*sys.argv[1:4], *map(int, sys.argv[4:]))
