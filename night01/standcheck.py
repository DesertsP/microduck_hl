"""Direct stationary branch evaluation under registered pushes with audit traces."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .bearing import Audit, diagnostics
from .drives import cases, configure
from .panel import hist, report
from .reliefsearch import build
from .score import assess
from .simulator import deadline, inputs


def roster(group):
    if group == "relief":
        out = {"base": np.r_[hist("hold01", 35), np.zeros(10)]}
        for gen in (12, 20, 25, 30, 38, 45, 54, 60, 68, 73, 79, 85, 91):
            p = np.array(hist("relief01", gen))
            out[f"r{gen}"] = p
            if gen in [20, 73, 91]:
                out[f"r{gen}off"] = np.r_[p[:27], np.zeros(10)]
        return out
    from .postures import poses

    return poses(group)


def init(group):
    global s, ctrl, ps, specs
    s = Audit()
    ctrl = build()
    ps = roster(group)
    specs = cases()


def evaluate(arg):
    seed, name, case = arg
    x, _ = inputs(seed, "stand")
    h = configure(s, seed, specs[case], len(x))
    y = s.run(ctrl, x, ps[name])
    if not np.allclose(s.xyz[: len(y), :, 0], y[:, 13:15], atol=1e-10, rtol=0.0):
        raise ValueError("foot tracing")
    return dict(
        seed=seed,
        name=name,
        case=case,
        task="stand",
        vx=0.0,
        compliance=s.c.compliance[0],
        **assess(y, "stand"),
        **diagnostics(y, s.xyz, h),
    )


def run(out, group, first, n, jobs, modes):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    ps = roster(group)
    t = time.monotonic()
    (root / "params.json").write_text(
        json.dumps({k: v.tolist() for k, v in ps.items()}, indent=1)
    )
    args = [(i, name, w) for i in range(first, first + n) for name in ps for w in modes]
    rows = []
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(group,)) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for k, row in enumerate(pool.map(evaluate, args)):
            rows.append(row)
            f.write(json.dumps(row) + "\n")
            if (k + 1) % 128 == 0:
                deadline()
                f.flush()
                print(k + 1, len(args), round(time.monotonic() - t, 1), flush=True)
    (root / "summary.json").write_text(
        json.dumps(
            {w: report([r for r in rows if r["case"] == w]) for w in modes}, indent=1
        )
    )
    print("done", len(rows), time.monotonic() - t, flush=True)


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], *map(int, sys.argv[3:6]), sys.argv[6:])
