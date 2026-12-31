"""Body frame tracking and independent per-direction stop checks."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import ctypes as ct
import json
import sys
import time
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .build import compile_c
from .hybrid import build as old
from .hybrid import pack
from .options import poly
from .panel import hist
from .score import angles, sliding, support, switches
from .simulator import HERE, Sim, deadline, inputs

SINGLE = {
    "forward": (0.16, 0.0, 0.0),
    "back": (-0.16, 0.0, 0.0),
    "left": (0.0, 0.16, 0.0),
    "right": (0.0, -0.16, 0.0),
    "ccw": (0.0, 0.0, 1.0),
    "cw": (0.0, 0.0, -1.0),
    "arcL": (0.16, 0.0, 0.8),
    "arcR": (0.16, 0.0, -0.8),
    "mixL": (0.14, 0.1, 0.65),
    "mixR": (-0.14, -0.1, -0.65),
}
MULTI = {
    "reverse": ["forward", "back", "forward"],
    "lateral": ["left", "right", "left"],
    "pivot": ["ccw", "cw", "ccw"],
    "blend": ["arcL", "mixR", "right", "ccw", "forward"],
}


def generate(seed, name):
    cmds = [SINGLE[name]] if name in SINGLE else [SINGLE[k] for k in MULTI[name]]
    n = 200 if len(cmds) == 1 else 125
    x, _ = inputs(seed, 150 + n * len(cmds), 0.0, noise=bool(seed))
    segments = []
    for i, cmd in enumerate(cmds):
        j = 50 + n * i
        x[j : j + n, :3] = cmd
        segments.append((j, j + n, cmd))
    return x, segments


def assess_motion(y, segments):
    tilt, yaw = angles(y)
    mask = int(np.bitwise_or.reduce(y[:, 15].astype(int)))
    hard = [
        key
        for i, key in enumerate(["limit", "fall", "support", "solver", "invalid"])
        if mask & (1 << i)
    ]
    slip = sliding(y)
    if slip > 0.05:
        hard.append("slide")
    reasons = set()
    details = []
    feet = support(y)
    pos = y[:, 0] + 1j * y[:, 1]
    local = np.diff(pos) * np.exp(-0.5j * (yaw[:-1] + yaw[1:]))
    for a, b, cmd in segments:
        if len(y) < b:
            break
        delta = local[a - 1 : b - 1].sum()
        steps = switches(feet[a:b])
        if steps < (4 if b - a == 200 else 2):
            reasons.add("steps")
        if abs(delta) > 0.03 and not feet[a:b].any():
            hard.append("no_lift")
        dis = [delta.real, delta.imag, yaw[b - 1] - yaw[a - 1]]
        gains = []
        for q, d, k in zip(cmd, dis, ["vx", "vy", "w"], strict=True):
            if q:
                gain = float(d / (q * (b - a) * 0.02))
                if not 0.4 <= gain <= 1.8:
                    reasons.add(k)
                gains.append(gain)
            else:
                gains.append(None)
                bound = np.deg2rad(20) if k == "w" else 0.15
                if abs(d) > bound:
                    reasons.add(k + "_drift")
        details.append({"actual": list(map(float, dis)), "gain": gains, "steps": steps})
    j = segments[-1][1]
    stop = None
    if len(y) == j + 100:
        stop = float(abs(pos[j:] - pos[j - 1]).max())
        if stop > 0.05:
            reasons.add("brake")
        if not np.all(y[-25:, 7:9] >= 0.2):
            reasons.add("both_feet")
        if abs(pos[-25:] - pos[-26]).max() > 0.01:
            reasons.add("settle")
    else:
        reasons.add("truncated")
    return {
        "hard": sorted(set(hard)),
        "errors": sorted(reasons),
        "success": not (hard or reasons),
        "segments": details,
        "ticks": len(y),
        "stop": stop,
        "slip": slip,
        "tilt": float(tilt.max()),
        "jump": float(abs(np.diff(y[:, 64:78], axis=0)).max(initial=0)),
        "over_ticks": int(np.count_nonzero(y[:, 15].astype(int) & 1)),
        "contact_frames": int(np.any(y[:, 9:11], axis=1).sum()),
    }


def build():
    return ct.CDLL(
        str(
            compile_c(
                HERE / "omni.c",
                extra=[HERE / k for k in ("linear.h", "hold.h", "quiet.h")],
            )
        )
    ).control


def parameters(index, tune=1, root="runs/omni01"):
    p = pack("omd" + str(index), stand=hist("hold01", 35), base=root)
    p[2:64] = 0.0
    if tune == 0:
        p[2:14] = [0.39, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    elif tune == 1:
        p[2:14] = [0.39, 1.32, 1.45, 1.72, 1.24, 0.12, 2.1, 0.01, 0.15, 0.23, 0.06, 1.0]
    elif tune == 2:
        p[2:14] = [
            0.34,
            1.45,
            1.55,
            1.95,
            1.35,
            0.24,
            3.0,
            0.008,
            0.17,
            0.23,
            0.09,
            0.0,
        ]
    return p


def pool_for(group):
    if group == "reference":
        return {
            "onnx": "onnx",
            "runtime": "onnx",
            "old": poly("0-0.01", config=(0.78, 1, 6, 3, 0.018, 0.027)),
        }
    if group == "first":
        return {f"{k}-{t}": parameters(k, t) for k in range(6) for t in range(3)}
    from .omni_variants import choices

    return choices(group)


def init(group):
    global s, fn, baseline, cfg
    s = Sim()
    fn = build()
    baseline = old("nav.c")
    cfg = pool_for(group)


def evaluate(task):
    name, seed, label = task
    x, segments = generate(seed, name)
    s.reset(seed, seed % 4, profile="execution" if label == "runtime" else "export")
    p = cfg[label]
    if isinstance(p, str):
        y = s.run(p, x)
    else:
        y = s.run(baseline if label == "old" else fn, x, p)
    return dict(seed=seed, name=name, policy=label, **assess_motion(y, segments))


def summary(rows):
    out = {}
    groups = defaultdict(list)
    for r in rows:
        groups[r["policy"] + "/" + r["name"]].append(r)
    for name, a in groups.items():

        def metrics(z):
            return (
                np.round(np.percentile(z, [5, 50, 95], axis=0), 6).tolist()
                if z
                else None
            )

        out[name] = {
            "n": len(a),
            "passed": sum(r["success"] for r in a),
            "hard": sum(bool(r["hard"]) for r in a),
            "tracking": sum(not r["errors"] for r in a),
            "fail": Counter(v for r in a for v in r["errors"] + r["hard"]),
            "first": metrics([r["segments"][0]["actual"] for r in a if r["segments"]]),
            "stop": metrics([r["stop"] for r in a if r["stop"] is not None]),
            "tilt": metrics([r["tilt"] for r in a]),
        }
    return out


def run(out, group, first, n, jobs):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    cfg = pool_for(group)
    t = time.monotonic()
    args = [
        (name, i, k)
        for i in range(first, first + n)
        for name in [*SINGLE, *MULTI]
        for k in cfg
    ]
    rows = []
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(group,)) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for k, r in enumerate(pool.map(evaluate, args, chunksize=2)):
            rows.append(r)
            f.write(json.dumps(r) + "\n")
            if (k + 1) % 1024 == 0:
                deadline()
                f.flush()
                print(k + 1, len(args), time.monotonic() - t, flush=True)
    (root / "summary.json").write_text(json.dumps(summary(rows), indent=1))
    print("done", len(rows), time.monotonic() - t, flush=True)


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], *map(int, sys.argv[3:]))
