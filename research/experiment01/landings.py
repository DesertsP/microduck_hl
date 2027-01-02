"""Paired, phase-resolved stopping experiments. Start state shared within
each strength sweep, validated by a digest. Labels remain outside control code.
"""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import hashlib
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .drive_engine import Bench
from .drives import cases, configure
from .prime import build
from .rounds import second
from .score import angles, dist, sliding
from .simulator import deadline
from .steady import domain, settings

STRENGTHS = (0.0, 0.45, 0.67, 0.85)


def init():
    global ctrl, s, grid, cfg
    s = Bench()
    grid = cases()
    ctrl = build()
    cfg = {}
    for model in ["sen11", "sen6"]:
        configs = []
        for b in STRENGTHS:
            p = second(model=model, cap=0.38, b=b)
            p[2] = 11.0
            configs.append(p)
        cfg[model] = configs


def sample(arg):
    model, i = arg
    x, j, v = settings(i)
    r = np.random.default_rng([i, 4212])
    # Slightly varied velocity steady states, identical across stop laws.
    boost = r.uniform(-0.012, 0.026)
    world = "nominal" if i % 8 < 4 else domain(4 * (i // 8), "motor")
    start = None
    results = []
    for p in cfg[model]:
        p[53] = 0.02 + boost
        configure(s, i, grid[world], len(x))
        y = s.run(ctrl, x, p)
        pair = hashlib.sha256(y[:j].tobytes()).hexdigest()
        if start is None:
            start = pair
        elif pair != start:
            raise RuntimeError("initial state mismatch")
        if len(y) <= j:
            return {
                "seed": i,
                "model": model,
                "vx": v,
                "world": world,
                "early": True,
                "ticks": len(y),
                "status": int(y[-1, 15]),
            }
        if len(results) == 0:
            # These phase signals are calculated onboard from past commands.
            signals = (
                y[j, 16:50].tolist()
                + y[j - 1, 50:64].tolist()
                + s.state[190:192].tolist()
            )
            contacts = int((y[j - 1, 7:9] >= 0.2).sum())
        pts = y[j:, :2] - y[j - 1, :2]
        drift = dist(pts)
        tilt, _ = angles(y[j:])
        settled = bool(
            len(y) == j + 100
            and np.min(y[-25:, 7:9]) >= 0.2
            and dist(y[-25:, :2] - y[-26, :2]).max() <= 0.01
        )
        flags = int(np.bitwise_or.reduce(y[:, 15].astype(int)))
        du = np.diff(y[j - 1 :, 64:78], axis=0)
        results.append(
            [
                flags,
                int(settled),
                float(drift.max()),
                float(tilt.max()),
                float(abs(du).max()),
                float(sliding(y[j:])),
                float(abs(pts[:, 0]).max()),
                float(abs(pts[:, 1]).max()),
                float(np.linalg.norm(du, axis=1).max()),
                float(tilt[25:].max(initial=0.0)),
            ]
        )
    return {
        "seed": i,
        "model": model,
        "vx": v,
        "world": world,
        "early": False,
        "contact": contacts,
        "signals": signals,
        "results": results,
    }


def run(out, first, n, jobs):
    base = Path("runs") / out
    base.mkdir(exist_ok=False)
    meta = {
        "first": first,
        "n": n,
        "branches": STRENGTHS,
        "fields": [
            "status",
            "settled",
            "peak",
            "tilt",
            "delta",
            "slip",
            "dx",
            "dy",
            "norm",
            "lateTilt",
        ],
    }
    (base / "design.json").write_text(json.dumps(meta, indent=1))
    t = time.monotonic()
    args = [(k, i) for i in range(first, first + n) for k in ("sen11", "sen6")]
    with (
        ProcessPoolExecutor(jobs, initializer=init) as pool,
        (base / "stats.jsonl").open("x") as f,
    ):
        for k, row in enumerate(pool.map(sample, args)):
            f.write(json.dumps(row) + "\n")
            if (k + 1) % 512 == 0:
                f.flush()
                deadline()
                print(k + 1, len(args), round(time.monotonic() - t, 2), flush=True)
    print("done", len(args), time.monotonic() - t)


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:]))
