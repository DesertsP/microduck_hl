import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import ctypes as ct
import json
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .build import compile_c
from .score import assess
from .simulator import HERE, Sim, inputs


def load(n, root="runs/teach-40000", prefix="map"):
    with np.load(Path(root) / f"{prefix}{n}.npz") as a:
        cfg = np.zeros(64)
        cfg[:10] = (
            len(a["walk"]),
            len(a["idle"]),
            3,
            0.16,
            2.0,
            0.25,
            1.0,
            0.045,
            0.0,
            1.0,
        )
        return np.r_[cfg, a["scales"], a["walk"].ravel(), a["idle"].ravel()]


def init():
    global sim, control, tables
    sim = Sim()
    control = ct.CDLL(str(compile_c(HERE / "local.c"))).control
    tables = {n: load(n) for n in (48, 128, 256, 320)}


def one(args):
    n, k, mode, seed, vx = args
    p = tables[n]
    p[2] = k
    p[3:9] = [
        (0, 0, 0, 1, 0, 0),
        (0.16, 2.0, 0.25, 1, 0.045, 0),
        (0.2, 3.0, 0.1, 1.0, 0.10, 0.0),
    ][mode]
    sim.reset(seed, seed % 4)
    x, _ = inputs(seed, "short", vx)
    y = sim.run(control, x, p)
    row = assess(y)
    row.update(n=n, k=k, mode=mode, seed=seed, vx=vx)
    return row


if __name__ == "__main__":
    import itertools

    t = time.monotonic()
    with (
        ProcessPoolExecutor(16, initializer=init) as pool,
        open("runs/local01.jsonl", "x") as f,
    ):
        args = itertools.product(
            [48, 128, 256, 320], [1, 3, 6], [0, 1, 2], range(51000, 51064), [0.16, 0.2]
        )
        for j, row in enumerate(pool.map(one, args, chunksize=4)):
            f.write(json.dumps(row) + "\n")
            if (j + 1) % 384 == 0:
                f.flush()
                print(j + 1, round(time.monotonic() - t, 2), flush=True)
