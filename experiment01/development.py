"""Unsealed reference runs. One sparse development trace per condition."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .score import assess
from .simulator import Sim, inputs


def init():
    global sim
    sim = Sim()


def sample(item):
    idx, profile, vx, seed, fam, trace = item
    sim.reset(seed, fam, profile=profile)
    x, _stops = inputs(seed, "short", vx, noise=bool(seed))
    y = sim.run("onnx", x)
    row = assess(y)
    row.update(profile=profile, seed=seed, family=fam, vx=vx, index=idx)
    return row, y[:, 16:64].astype("f") if trace and len(y) == 350 else None


def walkset():
    p = Path("runs/ref01")
    p.mkdir(exist_ok=False)
    items = []
    for vx in [0.12, 0.16, 0.2, 0.24, 0.28, 0.32, 0.36, 0.4]:
        for i in range(256):
            items.append((len(items), "export", vx, 20001 + i, i % 4, True))
    for prof in ["execution", "ft_direct", "ft_filtered"]:
        for vx in [0.12, 0.16, 0.2]:
            for i in range(128):
                items.append((len(items), prof, vx, 20001 + i, i % 4, False))
    with (
        ProcessPoolExecutor(16, initializer=init) as pool,
        (p / "rows.jsonl").open("w") as f,
    ):
        t = time.monotonic()
        data = np.lib.format.open_memmap(
            p / "signal.npy", mode="w+", dtype="f", shape=(2048, 350, 48)
        )
        for row, y in pool.map(sample, items, chunksize=4):
            f.write(json.dumps(row) + "\n")
            if y is not None:
                data[row["index"]] = y
            if row["index"] % 256 == 255:
                f.flush()
                print(row["index"] + 1, time.monotonic() - t, flush=True)
        data.flush()


if __name__ == "__main__":
    walkset()
