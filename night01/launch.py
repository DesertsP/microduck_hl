"""Stress startup across latency pairs. No lag measurement is exposed to the policy."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .prime import build
from .rounds import second
from .score import angles, sliding, support, switches
from .simulator import Sim, deadline, inputs


def recipes():
    out = {}
    for j, model in enumerate(["sen11", "sen6"]):
        for v in (0.175, 0.21, 0.245):
            for frames in (0, 5, 10, 15, 20, 27):
                p = second(start=v, model=model)
                p[2] = frames + 1
                out[f"{j}-{v}-{frames}"] = p
    return out


def init():
    global s, fn, ps
    s = Sim()
    fn = build()
    ps = recipes()


def trial(args):
    seed, lag, imu, keys = args
    vx = (0.12, 0.16, 0.2)[seed % 3]
    x, _ = inputs(seed, 300, vx)
    x = x[:180]
    out = []
    for k in keys:
        c = s.reset(seed, seed % 4)
        c.lag, c.imu_lag = lag, imu
        y = s.run(fn, x, ps[k])
        tilt, _ = angles(y)
        change = np.abs(np.diff(np.vstack([s.w.home, y[:, 64:78]]), axis=0))
        status = int(np.bitwise_or.reduce(y[:, 15].astype(int)))
        pos = y[50:, 0] - y[min(49, len(y) - 1), 0]
        start = np.flatnonzero(pos >= 0.03)
        steps = switches(support(y[50:]))
        hard = bool(status or sliding(y) > 0.05 or (len(start) > 0 and steps == 0))
        valid = bool(
            not hard
            and len(start) > 0
            and start[0] < 75
            and steps >= 4
            and pos[-1] >= 0.4 * 2.6 * vx
        )
        out.append(
            {
                "name": k,
                "seed": seed,
                "vx": vx,
                "lag": lag,
                "imu": imu,
                "status": status,
                "hard": hard,
                "success": valid,
                "peak": float(tilt.max()),
                "steps": steps,
                "start": int(start[0]) if len(start) else None,
                "delta": float(change.max()),
                "delta99": float(np.percentile(change.max(1), 99)),
                "dx": float(pos[-1]) if len(pos) else 0.0,
            }
        )
    return out


def run(folder, first, n, jobs):
    base = Path("runs") / folder
    base.mkdir(exist_ok=False)
    t = time.monotonic()
    keys = list(recipes())
    args = [
        (i, a, b, keys[k : k + 6])
        for i in range(first, first + n)
        for a, b in [(3, 0), (3, 1), (6, 0), (6, 1)]
        for k in range(0, len(keys), 6)
    ]
    total = 0
    with (
        ProcessPoolExecutor(jobs, initializer=init) as pool,
        (base / "stats.jsonl").open("x") as f,
    ):
        for k, rows in enumerate(pool.map(trial, args)):
            for r in rows:
                f.write(json.dumps(r) + "\n")
                total += 1
            if (k + 1) % 1024 == 0:
                deadline()
                f.flush()
                print(total, round(time.monotonic() - t, 2), flush=True)
    print("done", total, time.monotonic() - t)


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:]))
