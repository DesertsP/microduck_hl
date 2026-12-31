"""Separate motor perturbation tests, not part of the blind suite."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import hashlib
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .drive_engine import Bench
from .drives import cases, configure, summarize
from .score import assess
from .simulator import deadline, inputs


def init(policy):
    global s, ctrl, params, specs
    s = Bench()
    if policy == "onnx":
        ctrl, params = "onnx", None
    else:
        from .frozen import load

        ctrl, params = load(policy)
    specs = cases()


def worker(arg):
    name, seed = arg
    data = []
    for task, vx in [("stand", 0.0), ("long", 0.16), ("long", 0.2)]:
        x, stops = inputs(seed, task, vx, noise=bool(seed))
        h = configure(s, seed, specs[name], len(x))
        fixed = hashlib.sha256(x.tobytes())
        for arr in [
            s.c.ground,
            s.c.compliance,
            s.m.geom_pos,
            s.m.jnt_axis,
            s.m.body_pos,
            s.d.qpos,
        ]:
            fixed.update(np.asarray(arr).tobytes())
        signature = hashlib.sha256(bytes(s.c))
        for arr in [
            s.m.body_mass,
            s.m.body_ipos,
            s.m.body_inertia,
            s.m.jnt_range,
            *s.attached[:3],
        ]:
            signature.update(arr.tobytes())
        y = s.run(ctrl, x, params, stopx=10 if task == "long" else 0)
        info = assess(y, task, stops)
        info["peak_lateral"] = float(abs(y[:, 1]).max())
        info.update(
            name=name,
            seed=seed,
            task=task,
            vx=vx,
            fixed=fixed.hexdigest(),
            config=signature.hexdigest(),
            **summarize(y, h),
        )
        data.append(info)
    return data


def run(out, policy, first, n, jobs):
    base = Path("runs") / out
    base.mkdir(exist_ok=False)
    (base / "design.json").write_text(
        json.dumps(
            {"policy": policy, "first": first, "n": n, "cases": cases()}, indent=1
        )
    )
    t = time.monotonic()
    seeds = list(range(first, first + n))
    if first == 171000:
        seeds.insert(0, 0)
    total = 0
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(policy,)) as pool,
        (base / "stats.jsonl").open("x") as f,
    ):
        for seed in seeds:
            deadline()
            same = None
            for rows in pool.map(worker, [(name, seed) for name in cases()]):
                signature = [r["fixed"] for r in rows]
                if same is None:
                    same = signature
                if signature != same:
                    raise ValueError("unpaired disturbance")
                for r in rows:
                    f.write(json.dumps(r) + "\n")
                total += len(rows)
            f.flush()
            print(seed, total, round(time.monotonic() - t, 1), flush=True)


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], *map(int, sys.argv[3:]))
