"""Physically motivated safeguards, tested beyond the tuning machines."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import ctypes as ct
import hashlib
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import failure
from .build import CACHE, compile_c
from .drive_engine import Bench
from .drives import cases, configure
from .pace import make
from .program import source as base_source
from .score import angles, dist, support, switches
from .simulator import HERE, deadline, inputs


def source():
    text = base_source()
    if text.count("API int control(") != 1:
        raise ValueError("unexpected source")
    return (
        text.replace("API int control(", "static int primary(")
        + "\n"
        + (HERE / "steady.c").read_text()
    )


def build():
    body = source().encode()
    path = CACHE / ("steady-" + hashlib.sha256(body).hexdigest()[:12] + ".c")
    if not path.exists():
        tmp = path.with_suffix(f".{os.getpid()}.tmp")
        tmp.write_bytes(body)
        try:
            tmp.rename(path)
        except FileExistsError:
            tmp.unlink()
    return ct.CDLL(str(compile_c(path))).control


def choice(
    k,
    pose=("hold01", 30),
    brake=("brake01", 40),
    model="sen11",
    coef="0-0.01",
    beta=1.0,
):
    p = make(model=model, coef=coef, standing=pose, braking=brake, beta=beta)
    p[53:56] = 0.038, 1.8, 0.2
    p[58:64] = [0.0, 0.0, 14.0, 0.0, 0.38, 0.205]
    p[91:96] = [0.032, 0.0, 0.0, 22.0, 25.0]
    if k == 0:
        p[62:64] = 0.0
    if k == 2:
        p[58:60] = 0.45, 0.038
    if k == 3:
        p[58:60] = 0.88, 0.068
    if k == 4:
        p[61] = 1.0
    if k == 5:
        p[61] = 1.0
        p[94:96] = 12.0, 20.0
    if k == 6:
        p[58:60] = 0.75, 0.062
        p[61] = 1.0
    if k == 7:
        p[58:60] = 0.75, 0.062
        p[92:94] = 0.06, 0.072
        p[61] = 1.0
        p[94:96] = 13.0, 22.0
    return p


def collection(group):
    if group == "guard":
        config = {}
        for k in range(8):
            for j, beta in enumerate([0.0, 0.9]):
                config[f"guard{k}-{j}"] = choice(k, beta=beta)
        return config
    from .rounds import designs

    return designs(group)


def init(group):
    global s, ctrl, cfg, mech
    s = Bench()
    s.reset()
    failure.frame = s.d.xmat.reshape(-1, 3, 3).copy()
    ctrl = build()
    cfg = collection(group)
    mech = cases()


def settings(i):
    # Deliberately alternate command phases; identical timing across policies.
    rng = np.random.default_rng([i, 468])
    length = int(rng.integers(106, 280))
    vx = [0.12, 0.16, 0.2][int(rng.integers(3))]
    x, _ = inputs(i, length + 150, vx)
    j = length + 50
    return x, j, vx


def domain(i, mode):
    if mode == "ordinary":
        return "nominal"
    if mode == "motor":
        labels = [
            "LAnkleSlow",
            "RAnkleSlow",
            "lowClamp",
            "rampClamp",
            "LKneeWeak",
            "RKneeWeak",
            "LLegWeak",
            "RLegWeak",
            "LLegLag5",
            "RLegLag5",
            "joint_mix",
            "jitter",
            "LLegHot20",
            "RLegHot20",
            "LAnkleDrop",
            "RAnkleDrop",
            "ankleMount+1",
            "ankleMount-1",
            "LHipZero+1",
            "RHipZero+1",
            "LKneeZero-1",
            "RKneeZero-1",
            "LLoadWeak",
            "RLoadWeak",
        ]
        return labels[(i // 4) % len(labels)]
    return mode


def measure(y, j):
    tilt, _ = angles(y)
    status = y[:, 15].astype(int)
    flags = np.bitwise_or.reduce(status)
    change = np.abs(np.diff(np.vstack([s.w.home, y[:, 64:78]]), axis=0))
    lead = dist(y[-25:, :2] - y[-26, :2]).max() if len(y) >= 26 else None
    dx = float(y[min(len(y) - 1, j - 1), 0] - y[min(49, len(y) - 1), 0])
    steps = switches(support(y[50:j]))
    start = bool(len(y) > 125 and max(y[50:125, 0] - y[49, 0]) >= 0.03)
    halt = float(dist(y[j:, :2] - y[j - 1, :2]).max()) if len(y) > j else None
    settle = bool(len(y) == j + 100 and lead <= 0.01 and np.all(y[-25:, 7:9] >= 0.2))
    slip = float(failure.assess(y, "long")["slip"])
    hard = bool(flags or slip > 0.05 or (steps == 0 and dx > 0.03))
    return {
        "ticks": len(y),
        "status": int(flags),
        "hard": hard,
        "fall": bool(flags & 2),
        "limit": bool(flags & 1),
        "early": bool(flags and len(y) <= j),
        "brake_fail": bool(flags and len(y) > j),
        "tilt": float(tilt.max()),
        "late_peak": float(tilt[j:].max()) if len(y) > j else None,
        "slip": slip,
        "start": start,
        "dx": dx,
        "steps": steps,
        "stop": halt,
        "settle": settle,
        "double": int((y[j - 1, 7:9] >= 0.2).sum()) if len(y) >= j else None,
        "delta": float(change.max()),
        "delta99": float(np.percentile(change.max(1), 99)),
        "complete": bool(not hard and start and steps >= 1 and settle and halt <= 0.05),
    }


def evaluate(task):
    keys, i, mode = task
    x, j, vx = settings(i)
    test = domain(i, mode)
    rows = []
    for key in keys:
        h = configure(s, i, mech[test], len(x))
        y = s.run(ctrl, x, cfg[key])
        info = measure(y, j)
        rows.append(
            dict(
                name=key,
                seed=i,
                mode=mode,
                case=test,
                vx=vx,
                stop_tick=j,
                rms=float(np.sqrt(h[: len(y), 18:].mean(0).max())),
                **info,
            )
        )
    return rows


def run(out, group, start, n, jobs, modes):
    base = Path("runs") / out
    base.mkdir(exist_ok=False)
    cfg = collection(group)
    (base / "params.json").write_text(
        json.dumps({k: v[:96].tolist() for k, v in cfg.items()}, indent=1)
    )
    keys = list(cfg)
    args = [
        (keys[j : j + 4], i, k)
        for i in range(start, start + n)
        for k in modes
        for j in range(0, len(keys), 4)
    ]
    total = 0
    t = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(group,)) as pool,
        (base / "stats.jsonl").open("x") as f,
    ):
        for rows in pool.map(evaluate, args):
            for r in rows:
                f.write(json.dumps(r) + "\n")
                total += 1
            if total % 2048 == 0:
                deadline()
                f.flush()
                print(total, round(time.monotonic() - t, 1), flush=True)
    print("done", total, round(time.monotonic() - t, 1), flush=True)


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], *map(int, sys.argv[3:6]), sys.argv[6:])
