"""Cross-check full packages (including action margins) on independent held-back
development machines. Exact historical failures remain a separate group."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys, json, time
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
from collections import Counter, defaultdict
import numpy as np
from . import (
    frozen,
    vector,
    joystick,
    transfer,
    seven,
    risk_grid,
    omni,
    score,
    revision,
)
from .simulator import inputs, deadline


def init(packages):
    global actors, s
    transfer.init("11-1:5")
    s = transfer.sim
    actors = {}
    for folder in packages.split(","):
        if folder in ["export", "execution"]:
            actors[folder] = ("onnx", None)
        elif folder == "old":
            actors[folder] = (omni.build(), omni.parameters(1, 1))
        else:
            path = Path(folder)
            lib, p = frozen.open_package(path)
            actors[path.name] = (lib.control, p)


def suite(which, first, n):
    if which == "history":
        for i, d, _ in seven.CASES:
            yield i, d, "nominal", 0, False, "seven"
        for i, d, _ in seven.CASES:
            for f in (False, True):
                for shift in (-12, -6, -1, 0, 1, 6, 12):
                    if f or shift:
                        yield i, d, "nominal", shift, f, "mirror"
            for w in ("jitter", "LAnkleLag10", "RAnkleLag10", "joint_mix", "mixLoad"):
                yield i, d, w, 0, False, "near"
        for i in (124021, 124094, 124125):
            for w in ("nominal", "substep", "jitter"):
                yield i, "long16", w, 0, False, "endings"
            for j in (-2, -1, 1, 2):
                yield i + j, "long16", "nominal", 0, False, "ending_near"
    elif which == "drive":
        for i in range(first, first + n):
            for d in ("broad", "axes", "rapid", "reverse"):
                yield i, d, "nominal", 0, False, "continuous"
                w = [
                    "ankleMount+1",
                    "ankleMount-1",
                    "jitter",
                    "lowSagFloor",
                    "joint_mix",
                    "LLegHot20",
                    "RLegHot20",
                    "mixLoad",
                    "mixedFault",
                ][(i + len(d)) % 9]
                yield i, d, w, 0, False, "compound"
    elif which == "gait":
        for i in range(first, first + n):
            for d in ("short12", "short16", "short20", *omni.SINGLE, *omni.MULTI):
                yield i, d, "nominal", 0, False, "regular"
    elif which == "endurance":
        for i in range(first, first + n):
            for d in ("cycle", "stand", "long16", "long20"):
                yield i, d, "nominal", 0, False, "durability"
    elif which == "stress":
        for i in range(first, first + n):
            for w in (
                "substep",
                "jitter",
                "mixedFault",
                "mixLoad",
                "imu6",
                "randomAll",
                "ankleMount-1",
                "RLegHot20",
                "LAnkleDrop",
            ):
                k = np.random.default_rng([i, 25704])
                d = k.choice(
                    [
                        "mixR",
                        "pivot",
                        "back",
                        "short12",
                        "short16",
                        "short20",
                        "blend",
                        "lateral",
                        "cw",
                        "reverse",
                    ]
                )
                yield i, str(d), w, 0, False, "disturbance"
    else:
        raise KeyError(which)


def evaluate(arg):
    i, d, w, shift, flip, tag = arg
    task = d.rstrip("0123456789")
    v = 0.0
    if task in ("short", "long", "cycle", "stand"):
        if task in ("short", "long"):
            v = int(d[-2:]) * 0.01
        x, st = inputs(i, task, v)
    elif tag in ("continuous", "compound"):
        x, st = joystick.trace(i, d)
    else:
        x, st = risk_grid.motion(i, d, shift, flip)
    rows = []
    for k, (f, p) in actors.items():
        transfer.setup(s, i, transfer.worlds[w], w, x)
        if k == "execution":
            s.c.head, s.c.legs = 0.5, 0.7
        y = s.run(f, x, p, stopx=10 if task == "long" else 0)
        if task in ("short", "long", "cycle", "stand"):
            r = score.assess(y, task, st)
            r.update(task=task, vx=v)
            r = revision.dual(r)
        elif tag in ("continuous", "compound"):
            r = joystick.results(y, st)
        else:
            r = seven.record(s, y, st)
        r.update(
            policy=k,
            seed=i,
            command=d,
            world=w,
            shift=shift,
            flip=flip,
            partition=tag,
            trim=float(s.state[799]),
            trims=int(s.state[800:814].sum()),
            jump=float(abs(np.diff(y[:, 64:78], axis=0)).max(initial=0)),
        )
        rows.append(r)
    return rows


def run(key, packages, which, first, n, jobs):
    root = Path("runs") / key
    root.mkdir(exist_ok=False)
    tasks = [t for name in which.split(",") for t in suite(name, first, n)]
    (root / "design.json").write_text(json.dumps(dict(packages=packages, cases=tasks)))
    t = time.monotonic()
    stats = defaultdict(Counter)
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(packages,)) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for j, b in enumerate(pool.map(evaluate, tasks)):
            for r in b:
                f.write(json.dumps(r) + "\n")
                for k in ("all", r["command"], "w_" + r["world"]):
                    a = stats[r["policy"] + "/" + r["partition"] + "/" + k]
                    a["n"] += 1
                    a["pass"] += int(r["success"])
                    a["hard"] += int(bool(r["hard"]))
                    a["trim"] += int(r["trim"] > 0)
                    a.update(r["hard"] + r["errors"])
            if j % 32 == 0:
                deadline()
                f.flush()
                print(j, len(tasks), round(time.monotonic() - t, 2), flush=True)
    (root / "summary.json").write_text(json.dumps(stats, indent=1))


if __name__ == "__main__":
    run(*sys.argv[1:4], *map(int, sys.argv[4:]))
