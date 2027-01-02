"""Independent four-direction rises and physical tipping episodes, with public interlocks."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import guarded, seven, unified
from .recover_dev import SIDES
from .rise_world import Rise
from .score import angles
from .simulator import deadline


def init(group):
    global sim, fn, packets
    sim = Rise()
    fn = unified.test_library().simulate_guard
    base = seven.baseline()
    packets = {}
    for key in group.split(","):
        config = key.split("-")
        p = np.r_[base, np.full(500, 127.0)]
        p[3] = len(base)
        p[8:400] = unified.recovery(config[0])
        if "open" in config:
            p[160 + 5] = 0
        packets[key] = p


def one(arg):
    i, side, world, mode = arg
    out = []
    for key, packet in packets.items():
        dyn = mode.startswith("push")
        x, h = sim.pose(i, "up" if dyn else side, 500, world, settled=mode != "lift")
        flags = packet[-500:]
        flags.fill(127.0)
        if dyn:
            scale = float(mode[4:])
            vec = {"front": [1, 0], "back": [-1, 0], "left": [0, 1], "right": [0, -1]}[
                side
            ]
            x[40:46, 7:9] = np.array(vec) * scale
            flags[:75] = 31.0
        elif mode == "block":
            flags[:] = 63.0
        elif mode == "release":
            flags[:90] = 63.0
        elif mode == "missing":
            flags[37] = 125.0
        elif mode == "interrupted":
            flags[75] = 63.0
        elif mode == "stale":
            flags[0] = 126.0
        elif mode == "write":
            flags[77] = 119.0
        elif mode == "checksum":
            flags[55] = 123.0
        elif mode == "deadline":
            flags[45] = 111.0
        y = sim.run(fn, x, packet)
        state = sim.state.copy()
        state[512:1536] = state[2048:3072]
        r = guarded.assess(y, h, state)
        tilt, _ = angles(y)
        fell = np.flatnonzero(tilt > 45)
        first = int(fell[0]) if len(fell) else None
        eligible = np.flatnonzero(state[512 : 512 + len(y)] == 1)
        detect = int(eligible[0]) if len(eligible) else None
        r["confirmed"] = r["success"] and r["phase"] == 6
        r.update(
            key=key,
            seed=i,
            side=side,
            mode=mode,
            world=world,
            tilt45=first,
            detect=detect,
            peak_tilt=float(tilt.max()),
            lock_tick=r["phase_ticks"].get("7"),
        )
        out.append(r)
    return out


def scenarios(i, kind):
    for side in SIDES:
        if kind == "floor":
            yield i, side, "nominal", "floor"
            yield i, side, "nominal", "lift"
        elif kind == "dynamic":
            for power in (1, 3, 5, 7):
                yield i, side, "nominal", "push" + str(power)
        elif kind == "fault":
            for k in (
                "block",
                "release",
                "interrupted",
                "missing",
                "write",
                "stale",
                "checksum",
                "deadline",
            ):
                yield i, side, "nominal", k
        elif kind == "stress":
            for world in [
                "nominal",
                "lowSagFloor",
                "LLoadWeak",
                "RLoadWeak",
                "LAnkleLag10",
                "RAnkleLag10",
                "ankleMount+1",
                "ankleMount-1",
                "LKneeWeak",
                "RKneeWeak",
                "LLegHot20",
                "RLegHot20",
                "jitter",
                "mixedFault",
                "LAnkleDrop",
                "RAnkleDrop",
            ]:
                yield i, side, world, "floor"
        else:
            raise KeyError(kind)


def summarize(rows):
    groups = defaultdict(list)
    for r in rows:
        groups["/".join(r[k] for k in ("key", "side", "world", "mode"))].append(r)
    result = {}
    for k, z in groups.items():
        result[k] = {
            "n": len(z),
            "physical": sum(r["success"] for r in z),
            "confirmed": sum(r["confirmed"] for r in z),
            "lockout": Counter(str(r["reason"]) for r in z if r["phase"] == 7),
            "mask": Counter(str(r["mask"]) for r in z),
            "detected": sum(r["detect"] is not None for r in z),
            "tilted": sum(r["tilt45"] is not None for r in z),
            "started": sum(r["started"] for r in z),
            "force95": float(np.percentile([r["body_force"] for r in z], 95)),
        }
    return result


def run(name, group, kind, first, n, jobs):
    root = Path("runs") / name
    root.mkdir(exist_ok=False)
    tasks = [arg for i in range(first, first + n) for arg in scenarios(i, kind)]
    t = time.monotonic()
    rows = []
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(group,)) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for j, rs in enumerate(pool.map(one, tasks, chunksize=2)):
            for r in rs:
                f.write(json.dumps(r) + "\n")
            rows.extend(rs)
            if (j + 1) % 256 == 0:
                deadline()
                print(j + 1, len(tasks), round(time.monotonic() - t, 2), flush=True)
                f.flush()
    (root / "summary.json").write_text(json.dumps(summarize(rows), indent=1))


if __name__ == "__main__":
    run(*sys.argv[1:4], *map(int, sys.argv[4:]))
