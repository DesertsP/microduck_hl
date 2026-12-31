"""Paired timing, braking and reverse-start comparison on development machines."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import omni, predict, seven
from .drive_engine import Bench
from .drives import configure
from .score import support
from .simulator import deadline, inputs


def init(group):
    global sim, fn, policies
    sim = Bench()
    if group in ["local", "grid", "free"]:
        fn = predict.build()
        p = predict.cfg()
        policies = {k: (fn, p.copy()) for k in predict.configs()}
        for k, a in predict.configs().items():
            policies[k][1][int(p[1]) + 26 : int(p[1]) + 26 + len(a)] = a
        if group == "local":
            policies["old"] = (omni.build(), omni.parameters(1, 1))
    else:
        from .rescue_tune import designs

        policies = designs(group)


def motion(i, d, offset, flip):
    _, seg = omni.generate(i, d)
    a, b, c = seg[-1]
    seg[-1] = (a, b + offset, c)
    x, _ = inputs(i, b + offset + 100, 0.0)
    if flip:
        seg = [(l, h, (q[0], -q[1], -q[2])) for l, h, q in seg]
    for l, h, q in seg:
        x[l:h, :3] = q
    return x, seg


def roll(arg):
    i, d, offset, flip, spec = arg
    x, seg = motion(i, d, offset, flip)
    out = []
    for key, (ctrl, p) in policies.items():
        configure(sim, i, {"jitter": True} if spec.endswith("J") else {}, len(x))
        if spec[0] == "i":
            sim.c.imu_lag = int(spec[1])
            sim.c.lag = int(spec[3])
        if spec == "swap" or spec == "mean":
            a = np.array(sim.c.ground).reshape(3, 2)
            sim.c.ground[:] = (
                a[:, ::-1] if spec == "swap" else np.repeat(a.mean(1), 2)
            ).ravel()
        if spec == "noise":
            cmd = x.copy()
            cmd[:, 10:] *= 2.0
        else:
            cmd = x
        y = sim.run(ctrl, cmd, p)
        r = omni.assess_motion(y, seg)
        b = seg[-1][1]
        r.update(
            seed=i,
            task=d,
            offset=offset,
            flip=flip,
            spec=spec,
            policy=key,
            imu=int(sim.c.imu_lag),
            delay=int(sim.c.lag),
            end_support=int(support(y)[b - 1]) if len(y) >= b else None,
            events=sim.state[611:620].tolist(),
            protect=int(sim.state[0]),
        )
        out.append(r)
    return out


def cases(group, first, n):
    if group == "local":
        for i, d, _ in seven.CASES:
            for flip in [False, True]:
                for shift in range(-10, 11):
                    yield i, d, shift, flip, "nominal"
                for spec in [
                    "swap",
                    "mean",
                    "noise",
                    "jitterJ",
                    *[
                        f"i{a}e{b}{c}"
                        for a in [0, 1]
                        for b in [3, 4, 5, 6, 7]
                        for c in ["", "J"]
                    ],
                ]:
                    yield i, d, 0, flip, spec
    elif group == "grid":
        for i in range(first, first + n):
            rng = np.random.default_rng([4400, i])
            d = str(
                rng.choice(
                    [
                        "back",
                        "cw",
                        "right",
                        "mixL",
                        "mixR",
                        "pivot",
                        "lateral",
                        "reverse",
                        "blend",
                    ]
                )
            )
            shift = int(rng.integers(-12, 13))
            for a in (0, 1):
                for b in (3, 4, 5, 6, 7):
                    yield i, d, shift, bool(i % 3), f"i{a}e{b}"
            for spec in ["nominal", "noise", "jitterJ", "i1e6J"]:
                yield i, d, shift, bool(i % 3), spec
    else:
        for i in range(first, first + n):
            r = np.random.default_rng([4401, i])
            for d in [
                "back",
                "cw",
                "right",
                "mixL",
                "mixR",
                "pivot",
                "lateral",
                "reverse",
                "blend",
            ]:
                yield i, d, int(r.integers(-18, 19)), bool(r.integers(2)), "nominal"


def summary(rows):
    q = defaultdict(list)
    for r in rows:
        q[(r["policy"], r["spec"])].append(r)
    return {
        k + "/" + spec: {
            "n": len(z),
            "pass": sum(r["success"] for r in z),
            "hard": sum(bool(r["hard"]) for r in z),
            "reasons": Counter(v for r in z for v in r["errors"] + r["hard"]),
            "p95": {
                f: float(
                    np.percentile([r[f] for r in z if r[f] is not None] or [0], 95)
                )
                for f in ["slip", "stop", "jump", "tilt"]
            },
            "support": Counter(str(r["end_support"]) for r in z),
            "triggers": np.sum([np.array(r["events"]) > 0 for r in z], axis=0).tolist(),
        }
        for (k, spec), z in q.items()
    }


def run(name, group, first, n, jobs, scene=None):
    directory = Path("runs") / name
    directory.mkdir(exist_ok=False)
    tasks = list(cases(scene or group, first, n))
    t = time.monotonic()
    rows = []
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(group,)) as pool,
        (directory / "stats.jsonl").open("x") as f,
    ):
        for j, g in enumerate(pool.map(roll, tasks)):
            rows.extend(g)
            for r in g:
                f.write(json.dumps(r) + "\n")
            if (j + 1) % 128 == 0:
                deadline()
                print(j + 1, len(tasks), round(time.monotonic() - t, 2), flush=True)
                f.flush()
    (directory / "summary.json").write_text(json.dumps(summary(rows), indent=1))


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:6]), *sys.argv[6:])
