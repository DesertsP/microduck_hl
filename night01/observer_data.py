"""Development-only motion records. Scores and observables occupy separate arrays.

Estimate body translation and yaw-rate residuals from accumulated errors.
No test seeds or truth measurements enter the controller.
"""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .hybrid import Rig, pack
from .score import angles
from .simulator import deadline, inputs


def init():
    global rig, maps
    rig = Rig()
    base = json.loads(Path("runs/stand01/history.jsonl").read_text().splitlines()[55])[
        "best"
    ]
    maps = [pack(name, stand=base) for name in ["sen11", "sen6", "sen9", "sen0"]]


def collect(i):
    rng = np.random.default_rng([i, 414])
    seed = 100000 + i
    k = int(rng.choice(4, p=[0.55, 0.25, 0.1, 0.1]))
    p = maps[k]
    seconds = 24
    n = seconds * 50 + 100
    x, _ = inputs(seed, n + 100, 0.16)
    x = x[:n].copy()
    vx = rng.choice([0.16, 0.2])
    p[3:10] = (
        rng.uniform(0.04, 0.35),
        rng.uniform(1.6, 6),
        rng.uniform(0.01, 0.4),
        1.0,
        rng.uniform(0.006, 0.077),
        rng.uniform(-0.03, 0.054),
        0.85,
    )
    x[50:, 0] = vx
    y = rig.trial(p, seed, x)
    if len(y) < n or y[:, 15].any():
        return None
    tilt, yaw = angles(y)
    if tilt.max() > 16:
        return None
    # Input rows retain only causal sensors and prior commands.
    observable = np.empty((n, 49), dtype="f")
    observable[:, :34] = y[:, 16:50]
    observable[1:, 34:48] = y[:-1, 50:64]
    observable[0, 34:48] = 0
    observable[:, 48] = x[:, 0]
    # Evaluation error targets for offline calibration only.
    z = y[:, 0] + 1j * y[:, 1]
    v = np.gradient(z) * 50 * np.exp(-1j * yaw)
    labels = np.column_stack((v.real, v.imag, np.gradient(yaw) * 50))
    return observable, labels.astype("f"), [i, seed, k, vx, *p[3:10]]


def create(folder, total, jobs):
    root = Path("runs") / folder
    root.mkdir(exist_ok=False)
    specs = []
    tt = time.monotonic()
    with ProcessPoolExecutor(jobs, initializer=init) as pool:
        for idx in range(0, total, 256):
            deadline()
            pairs = list(pool.map(collect, range(idx, idx + 256), chunksize=2))
            obs, lbl, meta = zip(*[v for v in pairs if v is not None])
            np.savez(
                root / f"b{idx // 256}.npz",
                obs=np.stack(obs),
                labels=np.stack(lbl),
                meta=np.stack(meta),
            )
            specs.append(
                {
                    "first": idx,
                    "valid": len(obs),
                    "attempted": len(pairs),
                    "seconds": time.monotonic() - tt,
                }
            )
            (root / "collect.json").write_text(json.dumps(specs, indent=2))
            print(idx, len(obs), round(time.monotonic() - tt, 1), flush=True)
            if (root / "retire").exists():
                break


if __name__ == "__main__":
    create(sys.argv[1], int(sys.argv[2]), int(sys.argv[3]))
