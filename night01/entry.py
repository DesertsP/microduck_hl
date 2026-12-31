"""Explicit low-dimensional first-stride offsets, independent of sensor timing labels."""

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

from .build import CACHE, compile_c
from .drive_engine import Bench
from .drives import cases, configure
from .evolve import Search
from .prime import source as prior
from .rounds import second
from .score import angles, sliding, support, switches
from .simulator import HERE, deadline, inputs
from .steady import domain


def source():
    text = prior()
    if text.count("API int control(") != 1:
        raise ValueError("unexpected source")
    return (
        text.replace("API int control(", "static int initial(")
        + "\n"
        + (HERE / "entry.c").read_text()
    )


def build():
    content = source().encode()
    CACHE.mkdir(exist_ok=True, parents=True)
    path = CACHE / ("entry-" + hashlib.sha256(content).hexdigest()[:12] + ".c")
    if not path.exists():
        tmp = path.with_suffix(f".{os.getpid()}.tmp")
        tmp.write_bytes(content)
        try:
            tmp.rename(path)
        except FileExistsError:
            tmp.unlink()
    return ct.CDLL(str(compile_c(path))).control


def candidate(
    model="sen6", prime=10, start=0.245, pose=("hold01", 35), cap=0.38, b=0.58
):
    p = second(model=model, start=start, pose=pose, b=b, cap=cap)
    p[2] = 1 + prime
    return np.r_[p, np.zeros(24)]


def init(model):
    global s, ctrl, options, specs
    s = Bench()
    ctrl = build()
    options = [candidate(model, prime) for prime in (0, 5, 10, 20, 27)]
    specs = cases()


def evaluate(task):
    i, ps = task
    rng = np.random.default_rng([i, 1302])
    vx = rng.choice([0.12, 0.16, 0.2])
    x, _ = inputs(i, 300, vx)
    x = x[:160]
    lag, imu = [(3, 0), (3, 1), (6, 0), (6, 1)][
        rng.choice(4, p=[0.63, 0.12, 0.10, 0.15])
    ]
    mode = domain(i, "motor") if rng.random() < 0.38 else "nominal"
    p = options[rng.choice(5, p=[0.19, 0.18, 0.38, 0.1, 0.15])]
    p[63] = rng.uniform(0.218, 0.262)
    results = []
    for vec in ps:
        p[-24:] = vec
        configure(s, i, specs[mode], len(x))
        s.c.lag, s.c.imu_lag = lag, imu
        y = s.run(ctrl, x, p)
        if len(y) < len(x) or y[:, 15].any() or sliding(y) > 0.05:
            results.append([85 + 20 * (1 - len(y) / len(x)), 1.0, 0.0, 0.0, 0.0, 0.0])
            continue
        off = int(p[2]) + 49
        t = angles(y[off:])[0]
        phase = support(y[off:])
        steps = switches(phase)
        pos = y[50:, 0] - y[49, 0]
        reach = np.flatnonzero(pos >= 0.03)
        onset = reach[0] if len(reach) else 120
        dx = pos[-1]
        # Penalize forward collapse before effective weight transfer,
        # overlarge angle changes and high motor demand at the first lift.
        peaks = t[:50].max()
        move = np.abs(np.diff(y[off - 1 : off + 28, 64:78], axis=0))
        qmax = np.linalg.norm(move, axis=1).max()
        osc = np.linalg.norm(move, axis=1).mean()
        duty = np.flatnonzero(phase != 0)
        toe = duty[0] if len(duty) else 60
        cost = (
            0.39 * peaks
            + 0.23 * t.max()
            + 0.9 * max(t.max() - 7, 0)
            + 0.05 * onset
            + 0.095 * toe
            + 0.48 * max(toe - 10, 0)
            + 3.5 * max(4 - steps, 0)
            + 100 * max(0.12 - dx, 0)
            + 2 * qmax
            + 3 * osc
            + 0.12 * max(onset - 46, 0)
        )
        results.append([cost, 0.0, t.max(), steps, toe, qmax])
    return results


def run(out, model, jobs, gens):
    base = Path("runs") / out
    base.mkdir(exist_ok=False)
    scale = np.tile(
        [
            0.016,
            0.022,
            0.033,
            0.04,
            0.03,
            0.018,
            0.032,
            0.034,
            0.03,
            0.034,
            0.026,
            0.025,
        ],
        2,
    )
    opt = Search(np.zeros(24), scale, np.column_stack([-3 * scale, 3 * scale]), 1237)
    t = time.monotonic()
    bad = []
    total = 0
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(model,)) as pool,
        (base / "history.jsonl").open("x") as f,
    ):
        for g in range(gens):
            deadline()
            size = 36
            params = opt.propose(size)
            n = 16 if g < 40 else 24 if g < 80 else 40
            seeds = list(range(260000 + g * 60, 260000 + g * 60 + n))
            if bad:
                seeds += list(
                    map(int, opt.rng.choice(bad, min(len(bad), n // 4), replace=False))
                )
            args = [(i, p) for i in seeds for p in np.split(params, 6)]
            data = np.array(list(pool.map(evaluate, args))).reshape(
                len(seeds), size, -1
            )
            loss = data[:, :, 0]
            cost = (
                loss.mean(0)
                + 0.45 * np.percentile(loss, 90, axis=0)
                + 0.25 * loss.max(0)
                + 0.009 * ((params / scale) ** 2).sum(1)
            )
            top = cost.argmin()
            opt.update(cost)
            bad.append(seeds[loss[:n, top].argmax()])
            bad = bad[-64:]
            np.savez(
                base / f"g{g}.npz", params=params, seeds=seeds, data=data, cost=cost
            )
            total += size * len(seeds)
            rec = {
                "gen": g,
                "model": model,
                "seconds": time.monotonic() - t,
                "evals": total,
                "best": params[top].tolist(),
                "cost": cost[top],
                "summary": data[:, top].mean(0).tolist(),
                "worst": data[:, top].max(0).tolist(),
            }
            f.write(json.dumps(rec) + "\n")
            f.flush()
            if g % 5 == 0:
                print(
                    g, total, round(cost[top], 3), round(rec["seconds"], 2), flush=True
                )


if __name__ == "__main__":
    if sys.argv[1] == "entry01":
        # Queued dispatch was reassigned by the user before this job began.
        from . import omni_data, omni_fit

        print("P0 replacement for unstarted entry01: omni01", flush=True)
        omni_data.run("omni01", 10240, int(sys.argv[3]))
        omni_fit.run("omni01")
    else:
        run(sys.argv[1], sys.argv[2], *map(int, sys.argv[3:]))
