"""Off-policy identification and domain-randomized rollouts for planar twists."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .score import angles
from .simulator import Onnx, Sim, deadline, inputs


def init():
    global s, net
    s = Sim()
    net = Onnx()


def twist(r, k):
    vx = r.uniform(0.13, 0.34) * r.choice([1, -1])
    vy = r.uniform(0.11, 0.32) * r.choice([1, -1])
    yaw = r.uniform(0.48, 1.9) * r.choice([1, -1])
    if k == 0:
        return [vx, 0, 0]
    if k == 1:
        return [0, vy, 0]
    if k == 2:
        return [0, 0, yaw]
    if k == 3:
        return [vx, 0, yaw]
    if k == 4:
        return [0, vy, yaw]
    if k == 5:
        return [vx, vy, 0]
    if k == 6:
        return [vx, vy * 0.7, yaw * 0.8]
    return [r.uniform(-0.35, 0.35), r.uniform(-0.31, 0.31), r.uniform(-1.9, 1.9)]


def sample(i):
    r = np.random.default_rng([i, 4201])
    x, _ = inputs(i, 400, 0.0)
    for j in [35, 208]:
        k = r.choice(8, p=[0.12, 0.18, 0.18, 0.12, 0.09, 0.11, 0.1, 0.1])
        x[j : j + 124, :3] = twist(r, k)
        if r.random() < 0.46:
            x[j + 65 : j + 124, :3] = twist(r, r.integers(8))
    if i % 4 == 0:
        x[159:208, :3] = twist(r, r.integers(8))
    if i % 3 == 0:
        j = r.integers(40, 350)
        x[j : j + 5, 7:9] = r.uniform(-1, 1, 2)
    s.reset(i, i % 4)
    y = s.run("onnx", x)
    a = np.zeros((400, 52), dtype="f")
    unsafe = np.flatnonzero(angles(y)[0] > 18)
    n = int(unsafe[0]) if len(unsafe) else len(y)
    a[:n, :48] = y[:n, 16:64]
    a[:n, 48:51] = x[:n, :3]
    a[:n, 51] = 1.0
    # Query perturbed measurements on an independent subset. No weights
    # or layer representations are read.
    b = np.zeros((120, 66), dtype="f")
    idx = r.choice(max(n - 1, 1), len(b)) + 1
    b[:, :34] = a[idx, :34]
    b[:, 34:48] = a[idx - 1, 34:48]
    b[:, 48:52] = a[idx, 48:52]
    width = np.array(
        [0.75] * 3 + [0.05, 0.05, 0] + [0.07] * 14 + [2.0] * 14 + [0.10] * 14
    )
    b[:, :48] += r.normal(size=(len(b), 48)) * width * r.uniform(0.2, 1.7, (len(b), 1))
    b[:, 3:6] /= np.maximum(np.linalg.norm(b[:, 3:6], axis=1, keepdims=True), 0.01)
    v = np.zeros(61, dtype="f")
    for row in b:
        v[:51] = row[:51]
        row[52:] = net(v)
    return a, b, n, len(y)


def run(folder, n, jobs):
    root = Path("runs") / folder
    root.mkdir(exist_ok=False)
    a = np.lib.format.open_memmap(
        root / "data.npy", mode="w+", dtype="f", shape=(n, 400, 52)
    )
    b = np.lib.format.open_memmap(
        root / "dither.npy", mode="w+", dtype="f", shape=(n * 120, 66)
    )
    records = []
    start = time.monotonic()
    with ProcessPoolExecutor(jobs, initializer=init) as pool:
        for j, (x, y, k, t) in enumerate(
            pool.map(sample, range(311000, 311000 + n), chunksize=2)
        ):
            a[j] = x
            b[120 * j : 120 * (j + 1)] = y
            records.append([k, t])
            if (j + 1) % 512 == 0:
                deadline()
                print(j + 1, round(time.monotonic() - start, 1), flush=True)
    a.flush()
    b.flush()
    (root / "collect.json").write_text(json.dumps(records))
    print(
        "omni data", n, sum(r[0] for r in records), time.monotonic() - start, flush=True
    )


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:]))
