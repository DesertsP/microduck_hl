"""Run the independent fixed-mass grid in its own output directory."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import hashlib
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .payload import cases, reset
from .score import assess
from .simulator import Sim, deadline, inputs


def init(policy):
    global s, ctrl, params, scenarios
    s = Sim()
    if policy == "onnx":
        ctrl, params = "onnx", None
    else:
        from .frozen import load

        ctrl, params = load(policy)
    scenarios = cases()


def worker(arg):
    name, seed = arg
    data = []
    for task, vx in [("stand", 0.0), ("long", 0.16), ("long", 0.2)]:
        audit = reset(s, seed, scenarios[name])
        x, stops = inputs(seed, task, vx, noise=bool(seed))
        other = hashlib.sha256(bytes(s.c) + x.tobytes())
        for arr in [
            s.m.geom_pos,
            s.m.dof_armature,
            s.m.jnt_axis,
            s.m.jnt_range,
            s.m.body_pos,
            s.d.qpos,
        ]:
            other.update(arr.tobytes())
        y = s.run(ctrl, x, params, stopx=10 if task == "long" else 0)
        info = assess(y, task, stops)
        info["peak_lateral"] = float(abs(y[:, 1]).max())
        info.update(name=name, seed=seed, task=task, vx=vx, fixed=other.hexdigest())
        data.append(info)
    return data, {k: np.asarray(v).tolist() for k, v in audit.items()}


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
    if first == 120000:
        seeds.insert(0, 0)
    total = 0
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(policy,)) as pool,
        (base / "stats.jsonl").open("x") as f,
        (base / "audit.jsonl").open("x") as g,
    ):
        for seed in seeds:
            deadline()
            same = None
            for rows, record in pool.map(worker, [(name, seed) for name in cases()]):
                signature = [r["fixed"] for r in rows]
                if same is None:
                    same = signature
                if signature != same:
                    raise ValueError("unpaired disturbance")
                g.write(
                    json.dumps(dict(seed=seed, name=rows[0]["name"], **record)) + "\n"
                )
                for r in rows:
                    f.write(json.dumps(r) + "\n")
                total += len(rows)
            f.flush()
            g.flush()
            print(seed, total, round(time.monotonic() - t, 1), flush=True)


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], *map(int, sys.argv[3:]))
