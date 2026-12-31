"""Paired development trials for compact recovery maneuvers. Always include a control."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import balance_rise as br
from .simulator import deadline


def grid(names):
    base = br.initial("back02_84", 7)
    out = {"back02_84": base}
    for name in names.split(","):
        rows = [
            json.loads(l)
            for l in (Path("runs") / name / "history.jsonl").read_text().splitlines()
        ]
        successful = sorted(rows, key=lambda r: r["metrics"][0])[:7]
        chosen = {r["gen"] for r in successful + rows[-19::3]}
        for g in sorted(chosen):
            out[f"{name}_{g}"] = br.load(f"{name}_{g}")
        out[f"trim{int(rows[0]['best'][2])}"] = br.initial(
            "back02_84", int(rows[0]["best"][2])
        )
    return out


def run(directory, names, first, n, jobs):
    root = Path("runs") / directory
    root.mkdir(exist_ok=False)
    cfg = grid(names)
    (root / "params.json").write_text(
        json.dumps({k: a.tolist() for k, a in cfg.items()})
    )
    policies = list(cfg)
    samples = []
    worlds = [
        "lowSagFloor",
        "LKneeWeak",
        "RKneeWeak",
        "warm10",
        "LLoadWeak",
        "RLoadWeak",
        "ankleMount+1",
        "ankleMount-1",
    ]
    for i in range(first, first + n):
        samples.append((i, "nominal"))
        if (i - first) % 8 < 4:
            samples.append((i, worlds[((i - first) // 8) % len(worlds)]))
    poses = np.array(list(cfg.values()))
    start = time.monotonic()
    vals = np.zeros((len(samples), len(poses), 8))
    with (
        ProcessPoolExecutor(jobs, initializer=br.init) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for j, r in enumerate(pool.map(br.trial, [(i, w, poses) for i, w in samples])):
            for name, v in zip(policies, r, strict=True):
                f.write(json.dumps([name, *samples[j], *v]) + "\n")
            vals[j] = r
            if (j + 1) % 64 == 0:
                deadline()
                print(
                    j + 1, len(samples), round(time.monotonic() - start, 1), flush=True
                )
                f.flush()
    summary = {}
    for w in ["nominal", "stress", *worlds]:
        take = [
            j
            for j, (_, d) in enumerate(samples)
            if (d != "nominal" if w == "stress" else d == w)
        ]
        q = vals[take]
        if len(q) == 0:
            continue
        summary[w] = {
            k: {
                "n": len(take),
                "wins": int(q[:, i, 1].sum()),
                "p95": np.percentile(q[:, i, :], 95, axis=0).tolist(),
                "max": q[:, i, :].max(0).tolist(),
            }
            for i, k in enumerate(cfg)
        }
    (root / "summary.json").write_text(json.dumps(summary, indent=1))
    print("complete", len(samples) * len(poses), flush=True)


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:]))
