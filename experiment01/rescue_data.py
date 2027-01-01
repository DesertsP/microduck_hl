"""Collect ordinary, perturbed and delayed transitions. Teacher calls are offline only."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import omni, seven, unified
from .drive_engine import Bench
from .drives import configure
from .score import angles
from .simulator import Onnx, deadline, inputs


def init():
    global sim, fn, p, net
    sim = Bench()
    fn = unified.build()
    p = seven.baseline()
    net = Onnx()


def sample(i):
    rng = np.random.default_rng([i, 202701])
    keys = ["cw", "ccw", "back", "mixL", "mixR", "left", "right", "arcL", "arcR"]
    label = rng.choice(keys, p=[0.14, 0.11, 0.17, 0.12, 0.16, 0.10, 0.10, 0.05, 0.05])
    n = int(rng.integers(123, 275))
    x, _ = inputs(i, n + 140, 0.0)
    x[50:n, :3] = np.array(omni.SINGLE[label]) * rng.uniform(0.72, 1.22, 3)
    if rng.random() < 0.5:
        x[50:93, :3] = omni.SINGLE[rng.choice(keys)]
    if rng.random() < 0.57:
        t = int(rng.choice([rng.integers(53, 112), rng.integers(n - 22, n + 9)]))
        a = rng.uniform(-np.pi, np.pi)
        x[t : t + 5, 7:9] = rng.uniform(0.45, 1.5) * np.array([np.cos(a), np.sin(a)])
    jitter = rng.random() < 0.28
    configure(sim, i, {"jitter": jitter}, len(x))
    if rng.random() < 0.43:
        sim.c.lag = rng.integers(5, 8)
        sim.c.imu_lag = 1
    y = sim.run(fn, x, p)
    cut = np.flatnonzero((angles(y)[0] >= 17) | (y[:, 15] != 0))
    m = int(cut[0]) if len(cut) else len(y)
    window = np.unique(
        np.r_[np.arange(50, 97), np.arange(n - 12, n + 71), np.arange(m - 33, m)]
    )
    window = window[(window > 0) & (window < m)]
    if len(window) > 112:
        window = np.sort(rng.choice(window, 112, replace=False))
    data = np.zeros((112, 84), dtype="f")
    for j, t in enumerate(window):
        o = np.zeros(61, dtype="f")
        o[:34] = y[t, 16:50]
        o[34:48] = y[t - 1, 50:64]
        o[48:51] = x[t, :3]
        data[j, :51] = o[:51]
        data[j, 51:65] = y[t, 50:64]
        data[j, 65:79] = net(o)
        data[j, 79:84] = [t, n, sim.c.imu_lag, sim.c.lag, 1.0]
    return data, [
        i,
        n,
        len(y),
        m,
        len(window),
        int(sim.c.imu_lag),
        int(sim.c.lag),
        int(jitter),
    ]


def run(name, first, n, jobs):
    root = Path("runs") / name
    root.mkdir(exist_ok=False)
    rows = []
    out = np.lib.format.open_memmap(
        root / "queries.npy", mode="w+", dtype="f", shape=(n, 112, 84)
    )
    t = time.monotonic()
    with ProcessPoolExecutor(jobs, initializer=init) as pool:
        for j, (data, stats) in enumerate(
            pool.map(sample, range(first, first + n), chunksize=3)
        ):
            out[j] = data
            rows.append(stats)
            if (j + 1) % 512 == 0:
                deadline()
                print(j + 1, round(time.monotonic() - t, 2), flush=True)
    out.flush()
    (root / "collect.json").write_text(json.dumps(rows))


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:]))
