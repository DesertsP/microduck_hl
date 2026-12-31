"""Dither operating points to identify off-trajectory gains using the reference as an offline instrument."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .simulator import Onnx, deadline


def init(source):
    global net, signals
    net = Onnx()
    signals = np.load(source / "data.npy", mmap_mode="r")


def probe(i):
    deadline()
    r = np.random.default_rng(999121 + i)
    a = signals[i * 32 : i * 32 + 32]
    b = np.zeros((32, 400, 66), dtype="f")
    b[:, :, :34] = a[:, :, :34]
    b[:, 1:, 34:48] = a[:, :-1, 34:48]
    b[:, :, 48:52] = a[:, :, 48:52]
    b = b.reshape(-1, 66)
    width = np.array(
        [0.75] * 3 + [0.05, 0.05, 0] + [0.07] * 14 + [2.0] * 14 + [0.10] * 14
    )
    b[:, :48] += r.normal(size=(len(b), 48)) * width * r.uniform(0.20, 1.8, (len(b), 1))
    b[:, 3:6] /= np.linalg.norm(b[:, 3:6], axis=1, keepdims=True)
    v = np.zeros(61, dtype="f")
    for row in b:
        v[:51] = row[:51]
        row[52:] = net(v)
    return b


if __name__ == "__main__":
    source = Path("runs/teach-40000")
    out = np.lib.format.open_memmap(
        source / "dither.npy", mode="w+", dtype="f", shape=(8192 * 400, 66)
    )
    t = time.monotonic()
    with ProcessPoolExecutor(15, initializer=init, initargs=(source,)) as pool:
        for k, b in enumerate(pool.map(probe, range(256))):
            out[k * len(b) : (k + 1) * len(b)] = b
            if k % 32 == 31:
                print(k + 1, time.monotonic() - t, flush=True)
    out.flush()
