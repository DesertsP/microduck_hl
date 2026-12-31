"""Tail minimization over foot spread, toe direction and support posture.
Rank on all loaded travel, including contact changes, then test intact 600 s."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
from . import holdsearch as h
from .panel import hist
from .score import angles, assess
from .simulator import deadline, inputs

PARENTS = ("hold01_35", "quiet03_75")


def parent(name):
    d, g = name.split("_")
    return np.array(hist(d, int(g)))


def roster(group):
    if group == "geometry":
        out = {k: parent(k) for k in PARENTS}
        for i, k in enumerate(PARENTS):
            # Complementary coupled adjustments to hip/knee/ankle preserve foot pitch.
            for j in range(42):
                a = parent(k)
                levels = [-1.0, 1.0]
                b = [levels[(j >> bit) & 1] for bit in range(5)]
                if j >= 32:
                    b = [0.0] * 5
                    b[(j - 32) // 2] = levels[j % 2]
                a[0] += 0.016 * b[0]
                a[19] += 0.019 * b[1]
                a[1] += 0.028 * b[2] - 0.007 * b[3]
                a[2] += 0.056 * b[2]
                a[3] += 0.028 * b[2] + 0.007 * b[3]
                if b[4]:
                    a[13] = 4.0 if b[4] < 0 else 16.0
                out[f"s{i}p{j}"] = a
        return out
    if group.startswith("follow"):
        d = group.split("-")[1]
        records = json.loads(Path("runs", d, "summary.json").read_bytes())
        keys = sorted(
            records,
            key=lambda k: (
                records[k]["falls"],
                records[k]["recover"],
                records[k]["cost"],
            ),
        )[:6]
        src = json.loads(Path("runs", d, "params.json").read_bytes())
        return {k: np.array(src[k]) for k in dict.fromkeys([*PARENTS, *keys])}
    raise KeyError(group)


def begin(group):
    global designs
    designs = roster(group)
    h.init()


def trial(args):
    i, k, n = args
    x, _ = inputs(i, "stand", 0.0)
    x = x[:n]
    h.s.reset(i, i % 4)
    y = h.s.run(h.control, x, designs[k])
    r = assess(y, "stand")
    path = y[:, 11:13] * (y[:, 7:9] > 0.2)
    push = np.arange(len(y)) % 500
    quiet = ((push < 250) | (push >= 340)) & (np.arange(len(y)) > 100)
    each = path.sum(0) * 1000
    tail = path[quiet].sum(0) * 1000
    peak = angles(y)[0]
    worst = max(
        (peak[j + 80 : j + 130].max() for j in range(250, len(y) - 130, 500)),
        default=999.0,
    )
    drift = r["peak_displacement"] * 1000
    result = float(
        (
            path[:125].sum(0) * 1000
            + (each - path[:125].sum(0) * 1000) * 29875 / (n - 125)
        ).max()
    )
    cost = (
        result
        + 0.75 * max(0, result - 45)
        + 1.5 * r["tilt"]
        + 0.35 * drift
        + 8 * max(0, drift - 19)
        + 8 * max(0, r["tilt"] - 7)
        + 30 * max(0, worst - 3.5)
    )
    if len(y) != n or int(y[:, 15].max()) != 0:
        cost = 650.0
    values = dict(
        seed=i,
        name=k,
        predicted=result,
        path=each.tolist(),
        quiet=tail.tolist(),
        tilt_peak=r["tilt"],
        late=float(worst),
        drift=drift,
        frames=len(y),
        cost=cost,
        fall="fall" in r["hard"],
        interrupted=len(y) < n,
    )
    if n == 30000:
        values.update(r)
    return values


def run(out, group, first, n, jobs, frames):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    a = roster(group)
    (root / "params.json").write_text(json.dumps({k: v.tolist() for k, v in a.items()}))
    tasks = [(i, k, frames) for i in range(first, first + n) for k in a]
    rows = {k: [] for k in a}
    t = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=begin, initargs=(group,)) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for j, r in enumerate(pool.map(trial, tasks)):
            rows[r["name"]].append(r)
            f.write(json.dumps(r) + "\n")
            if j % 128 == 0:
                deadline()
                f.flush()
                print(j, len(tasks), round(time.monotonic() - t, 1), flush=True)
    summary = {}
    for k, z in rows.items():
        costs = np.array([r["cost"] for r in z])
        summary[k] = dict(
            n=len(z),
            passed=sum(r.get("success", 0) for r in z) if frames == 30000 else None,
            falls=sum(r["fall"] or r["interrupted"] for r in z),
            recover=sum(r["late"] > 4 for r in z),
            cost=float(costs.mean() + 0.42 * np.percentile(costs, 92)),
            path=np.percentile([r["predicted"] for r in z], [50, 90, 95, 100]).tolist(),
        )
    (root / "summary.json").write_text(json.dumps(summary, indent=1))


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:]))
