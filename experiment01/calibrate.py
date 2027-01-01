"""Pre-search protocol calibration, no hidden cases."""

import itertools
import json
import os
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np

from lab.policy import PROFILES, Adapter, Onnx, fixed, load_bundle
from lab.world import Case, World, dev_case


def init():
    global world, network
    world = World(load_bundle())
    network = Onnx()


def push(args):
    who, seed, impulse, angle = args
    w = world
    w.reset(dev_case(seed) if seed else Case())
    a = Adapter(w.home, PROFILES["export"])
    pi = network if who == "onnx" else fixed
    ff = np.array([np.cos(angle * np.pi / 4), np.sin(angle * np.pi / 4)]) * impulse * 10
    tilt = []
    dist = []
    over = 0
    for t in range(250):
        w.d.xfrc_applied[1, :2] = ff if 100 <= t < 105 else 0.0
        u = a.map(pi(a.observe(w.sense(), [0, 0, 0])))
        over += int(np.any((u < w.low) | (u > w.high)))
        w.advance(u)
        tilt.append(np.degrees(np.arccos(np.clip(w.d.xmat[1, 8], -1, 1))))
        dist.append(np.linalg.norm(w.d.qpos[:2]))
        if tilt[-1] > 45:
            break
    rec = next(
        (
            i / 50
            for i in range(76)
            if i + 155 <= len(tilt) and max(tilt[i + 105 : i + 155]) <= 4
        ),
        None,
    )
    return [
        who,
        seed,
        impulse,
        angle,
        float(max(tilt)),
        float(max(dist)),
        over,
        rec,
        len(tilt),
    ]


if __name__ == "__main__":
    out = Path("runs/impulse")
    out.mkdir(parents=True, exist_ok=False)
    for n in [4, 8, 12, 16]:
        start = time.monotonic()
        with ProcessPoolExecutor(n, initializer=init) as pool:
            list(pool.map(push, [("onnx", 0, 0.03, 0)] * n))
            ready = time.monotonic()
            args = itertools.product(
                ["onnx", "fixed"],
                [0, 1100 + n, 1101 + n, 1102 + n],
                [0.03, 0.06, 0.09, 0.12],
                range(8),
            )
            rows = list(pool.map(push, args))
            end = time.monotonic()
        stats = {
            "workers": n,
            "warmup": ready - start,
            "elapsed": end - ready,
            "sim_sec_per_sec": sum(r[-1] for r in rows) / 50 / (end - ready),
        }
        print(stats, flush=True)
        (out / f"w{n}.json").write_text(json.dumps({"stats": stats, "rows": rows}))
