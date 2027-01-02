"""Offline ONNX rollouts for phase-conditioned feedback identification."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .simulator import Sim, inputs


def init():
    global s
    s = Sim()


def sample(i):
    r = np.random.default_rng(i)
    s.reset(i, i % 4)
    x, _ = inputs(i, task=400)
    x[:, :3] = 0.0
    vx = r.uniform(0.148, 0.38)
    turn = r.uniform(-0.85, 0.85) if r.random() < 0.76 else 0
    lat = r.uniform(-0.065, 0.065) if r.random() < 0.58 else 0
    for k in (40, 210):
        x[k : k + 115, :3] = vx, lat, turn
        if i % 2:
            x[k + 65 : k + 115, :3] = r.uniform(0.155, 0.31), -lat, -turn
        turn = -turn
    if i % 5 == 0:
        x[:, 1] = 0.0
        x[:, 0] = np.where(x[:, 0] > 0.0, 0.20, 0.0)
    for k in (20, 130, 188, 270, 345):
        angle = r.uniform(-np.pi, np.pi)
        x[k : k + 5, 7:9] = np.array([np.cos(angle), np.sin(angle)]) * np.float64(
            r.uniform(0.2, 1.3)
        )
    y = s.run("onnx", x)
    n = len(y)
    data = np.zeros((400, 52), dtype=np.float32)
    data[:n, :48] = y[:, 16:64]
    data[:n, 48:51] = x[:n, :3]
    data[:n, 51] = 1.0
    return data, n


if __name__ == "__main__":
    first, n = map(int, sys.argv[1:])
    path = Path(f"runs/teach-{first}")
    path.mkdir(exist_ok=False)
    out = np.lib.format.open_memmap(
        path / "data.npy", mode="w+", dtype="f", shape=(n, 400, 52)
    )
    lengths = []
    t = time.monotonic()
    with ProcessPoolExecutor(15, initializer=init) as pool:
        for k, (data, j) in enumerate(
            pool.map(sample, range(first, first + n), chunksize=4)
        ):
            out[k] = data
            lengths.append(j)
            if (k + 1) % 1024 == 0:
                print(k + 1, time.monotonic() - t, sum(lengths), flush=True)
    out.flush()
    (path / "lengths.json").write_text(json.dumps(lengths))
