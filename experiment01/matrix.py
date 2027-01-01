"""Offline development screening. Results stored under ignored runs/."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import ctypes as ct
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from .build import compile_c
from .score import assess
from .simulator import HERE, Sim, inputs
from .trylocal import load


def init(code):
    global world, callback, cache
    world = Sim()
    callback = ct.CDLL(str(compile_c(HERE / code))).control
    cache = {}


def one(args):
    name, idx, seed, fam, vx, task, settings = args
    if name not in cache:
        cache[name] = load(name[3:], prefix=name[:3])
    p = cache[name]
    p[2 : 2 + len(settings)] = settings
    world.reset(seed, fam)
    x, stops = inputs(seed, task, vx, noise=bool(seed))
    y = world.run(callback, x, p, stopx=10 if task == "long" else 0)
    row = assess(y, task, stops)
    row.update(name=name, idx=idx, seed=seed, fam=fam, vx=vx, task=task)
    return row


def batch(folder, models, params, seeds, tasks, code="local.c", jobs=16):
    path = Path("runs") / folder
    path.mkdir(exist_ok=False)
    (path / "design.json").write_text(
        json.dumps(
            {
                "models": models,
                "params": params,
                "seeds": list(seeds),
                "tasks": tasks,
                "code": code,
            }
        )
    )
    items = (
        (name, idx, seed, seed % 4, vx, task, settings)
        for name in models
        for idx, settings in enumerate(params)
        for seed in seeds
        for task, vx in tasks
    )
    t = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(code,)) as pool,
        (path / "results.jsonl").open("w") as f,
    ):
        for i, row in enumerate(
            pool.map(one, items, chunksize=4 if tasks[0][0] == "short" else 1)
        ):
            f.write(json.dumps(row) + "\n")
            if i % 512 == 511:
                print(i + 1, round(time.monotonic() - t, 3), flush=True)
                f.flush()
        print("end", i + 1, time.monotonic() - t, flush=True)


if __name__ == "__main__":
    if sys.argv[1] == "rob":
        models = ["rob128", "rob256", "rob320", "rob384", "rob480", "rob512"]
        params = [[k, 0.16, 2.0, 0.25, 1.0, 0.045, 0.0, 0.9] for k in [1, 3, 6]]
        batch(
            "rob01",
            models,
            params,
            range(51100, 51612),
            [("short", 0.16), ("short", 0.2)],
        )

    elif sys.argv[1] == "endure":
        batch(
            "endure01",
            ["rob512"],
            [[1, 0.16, 2.0, 0.25, 1.0, 0.045, 0.0, 0.9]],
            range(52000, 52128),
            [("long", 0.16), ("long", 0.20), ("stand", 0.0), ("cycle", 0.0)],
        )
    elif sys.argv[1] == "sen":
        batch(
            "sen01",
            [f"sen{i}" for i in range(12)],
            [[1, 0.18, 3.0, 0.18, 1.0, 0.03, 0.012, 0.9]],
            range(51100, 51612),
            [("short", 0.16), ("short", 0.2)],
            jobs=5,
        )
