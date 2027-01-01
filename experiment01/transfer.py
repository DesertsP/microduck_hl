"""Common-input, development-only generalization probes for complete gait controllers.
Same requested commands and sensor perturbations for all entries. Keep underperformance.
"""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import hashlib
import json
import sys
import time
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import drives, omni, payload, risk_grid, vector
from .drive_engine import Bench
from .score import assess
from .simulator import deadline, inputs, rotation

SCENES = {
    "asym": "nominal LLegWeak RLegWeak LKneeWeak RKneeWeak ankleMount-1 ankleMount+1 LLoadWeak RLoadWeak joint_mix randomAll mixLoad",
    "timing": "nominal substep gyro imu6 jitter LAnkleLag10 RAnkleLag10 LAnkleDrop RAnkleDrop mixedFault LLegHot20 RLegHot20 lowSagFloor",
    "validation": "nominal jitter joint_mix mixLoad ankleMount+1 ankleMount-1 LLegHot20 RLegHot20 lowSagFloor",
}


def init(group):
    global sim, actors, worlds
    sim = Bench()
    worlds = drives.cases()
    spec = payload.cases()["randomAll"]
    worlds.update(
        {
            "randomAll": {"payload": spec},
            "mixLoad": {**worlds["joint_mix"], "payload": spec},
            "gyro": {},
            "imu6": {},
            "substep": {},
        }
    )
    if group == "sweep":
        group = "11-1:0,11-1:2,11-1:5,11-0:2,11-2:0,8-1:0,8-0:2,8-0:5,8-6:0"
    labels = group.split(",")
    f = vector.build()
    actors = {
        k: ("onnx", None) if k in ("onnx", "runtime") else (f, vector.choose(k))
        for k in labels
    }


def task(seed, cmd):
    if cmd.startswith("v"):
        v = int(cmd[1:]) * 0.01
        x, st = inputs(seed, "short", v)
        return x, st, v
    r = np.random.default_rng([seed, 1992])
    x, seg = risk_grid.motion(seed, cmd, int(r.integers(-18, 19)), bool(r.integers(2)))
    return x, seg, None


def setup(s, i, spec, key, x):
    h = drives.configure(s, i, spec, len(x))
    if key == "substep":
        # Same physical delay, twice the MuJoCo steps and actuator substeps.
        s.m.opt.timestep = 0.0025
        s.c.ticks = 8
        s.c.lag *= 2
    if key == "imu6":
        a = np.random.default_rng([i, 52293]).uniform(-6, 6, 3)
        s.c.rotation[:] = rotation(np.deg2rad(a)).ravel()
    return h


def item(args):
    seed, cmd, world = args
    x, seg, v = task(seed, cmd)
    if world == "gyro":
        x[:, 10:13] += np.array([0.00471, 0.00595, -0.00438])
    rows = []
    for label, (f, p) in actors.items():
        h = setup(sim, seed, worlds[world], world, x)
        tag = hashlib.sha256(bytes(sim.c) + x.tobytes())
        for a in [
            *sim.attached[:3],
            sim.m.body_mass,
            sim.m.body_ipos,
            sim.m.body_inertia,
            sim.m.jnt_range,
            sim.d.qpos,
        ]:
            tag.update(a.tobytes())
        if label == "runtime":
            sim.c.head, sim.c.legs = 0.5, 0.7
        y = sim.run(f, x, p)
        if v is not None:
            r = assess(y, "short", seg)
            r["jump"] = float(abs(np.diff(y[:, 64:78], axis=0)).max(initial=0))
        else:
            r = omni.assess_motion(y, seg)
        r.update(
            seed=seed,
            world=world,
            task=cmd,
            policy=label,
            fixed=tag.hexdigest(),
            delay_ms=1000 * sim.m.opt.timestep * sim.c.lag,
            imu=int(sim.c.imu_lag),
            low_v=float(h[: len(y), 2].min()),
            max_load=float(np.sqrt(h[: len(y), 18:].mean(0)).max()),
        )
        rows.append(r)
    assert len({r["fixed"] for r in rows}) == 1
    return rows


def aggregate(rows):
    score = defaultdict(Counter)
    for r in rows:
        for name in ("all", r["world"], "by_" + r["task"]):
            z = score[r["policy"] + "/" + name]
            z["n"] += 1
            z["pass"] += int(r["success"])
            z["hard"] += int(bool(r["hard"]))
            z.update(r["hard"] + r["errors"])
    return score


def run(out, group, scene, first, n, jobs):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    tasks = []
    cmds = [
        "back",
        "mixR",
        "pivot",
        "lateral",
        "reverse",
        "blend",
        "mixL",
        "cw",
        "right",
        "v12",
        "v16",
        "v20",
    ]
    for i in range(first, first + n):
        rng = np.random.default_rng([i, 1172])
        cs = rng.choice(cmds, 2, replace=False)
        for w in SCENES[scene].split():
            for cmd in cs:
                tasks.append((i, str(cmd), w))
    (root / "design.json").write_text(json.dumps({"group": group, "tasks": tasks}))
    t = time.monotonic()
    rows = []
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(group,)) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for j, a in enumerate(pool.map(item, tasks)):
            rows.extend(a)
            for r in a:
                f.write(json.dumps(r) + "\n")
            if (j + 1) % 128 == 0:
                deadline()
                f.flush()
                print(j + 1, len(tasks), round(time.monotonic() - t, 1), flush=True)
    (root / "summary.json").write_text(json.dumps(aggregate(rows), indent=1))


if __name__ == "__main__":
    run(*sys.argv[1:4], *map(int, sys.argv[4:]))
