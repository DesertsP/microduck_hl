"""Offline local system identification for pose-controlled actions.
No episode index, time index or raw demonstration sequence in deployed gains.
"""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import fit, fit2, skill_models, skills
from .arena import Arena
from .simulator import deadline


def init(name):
    global s, f, p, teacher
    s = Arena()
    f = skills.reference(name, skills.build())
    teacher = skill_models.model(name)
    p = skills.base(name)


def sample(arg):
    name, i = arg
    rng = np.random.default_rng([i, 225])
    n = skills.DURATION[name]
    x, _h = s.prepare(i, name)
    y = s.run(f, x, p)
    obs = np.zeros((n, 66), dtype="f")
    m = min(len(y) - 50, n)
    if m <= 1:
        return obs, obs.copy(), 0
    obs[:m, :34] = y[50 : 50 + m, 16:50]
    obs[:m, 34:48] = y[49 : 49 + m, 50:64]
    obs[:m, 48:51] = x[50 : 50 + m, :3]
    obs[:m, 51] = 1.0
    obs[:m, 52:] = y[50 : 50 + m, 50:64]
    # Exercise the teacher at perturbed measurements and at realistic
    # bounded previous commands, on the same side of the task switch.
    extra = obs.copy()
    lo = (np.array(s.c.low) - np.array(s.c.home)) / s.c.scale
    hi = (np.array(s.c.high) - np.array(s.c.home)) / s.c.scale
    level = rng.uniform(0.2, 1.6, (m, 1))
    width = np.array(
        [0.6] * 3 + [0.05, 0.05, 0] + [0.065] * 14 + [1.7] * 14 + [0.075] * 14
    )
    extra[:m, 34:48] = np.clip(extra[:m, 34:48], lo, hi)
    extra[:m, :48] += rng.normal(size=(m, 48)) * width * level
    extra[:m, 3:6] /= np.linalg.norm(extra[:m, 3:6], axis=1, keepdims=True)
    o = np.zeros(61, dtype="f")
    for row in extra[:m]:
        o[:51] = row[:51]
        row[52:] = teacher(o)
    return obs, extra, m


def collect(out, name, first, count, jobs):
    target = Path("runs") / out
    target.mkdir(exist_ok=False)
    n = skills.DURATION[name]
    a = np.lib.format.open_memmap(
        target / "measure.npy", mode="w+", dtype="f", shape=(count, n, 66)
    )
    b = np.lib.format.open_memmap(
        target / "aux.npy", mode="w+", dtype="f", shape=(count, n, 66)
    )
    t = time.monotonic()
    rows = []
    with ProcessPoolExecutor(jobs, initializer=init, initargs=(name,)) as pool:
        for j, (x, y, m) in enumerate(
            pool.map(
                sample, [(name, i) for i in range(first, first + count)], chunksize=2
            )
        ):
            a[j] = x
            b[j] = y
            rows.append(m)
            if (j + 1) % 256 == 0:
                deadline()
                print(name, j + 1, round(time.monotonic() - t, 1), flush=True)
    a.flush()
    b.flush()
    (target / "collect.json").write_text(
        json.dumps({"skill": name, "first": first, "count": count, "lengths": rows})
    )


def identify(out):
    torch = fit.torch = fit2.torch = fit.gpu_lib()
    torch.manual_seed(170027)
    torch.set_num_threads(2)
    target = Path("runs") / out
    if (target / "m0.npz").exists():
        raise FileExistsError

    def load(k):
        q = torch.as_tensor(
            np.load(target / (k + ".npy"), mmap_mode="c"), device="cuda"
        ).reshape(-1, 66)
        q = q[(q[:, 51] > 0) & (q[:, 34:48].abs().amax(1) < 6)]
        x = q[:, :52].contiguous()
        x[:, 5] += 1.0
        return x, q[:, 52:].contiguous()

    x, y = load("measure")
    xp, yp = load("aux")
    _, scale = fit.prepare(x[None, :100], False)
    for i, (n, amount, gain) in enumerate(
        [(96, 1.0, 1.0), (224, 1.7, 1.5), (240, 4.0, 1.0), (128, 0.3, 2.0)]
    ):
        sc = scale.copy()
        sc[:6] *= 2.1
        sc[6:20] *= 1.5
        sc[20:34] *= 1.35
        sc[48:51] *= gain * 1.8
        h = torch.tensor(sc, device="cuda")
        table = fit2.local((x, y, x * h), (xp, yp, xp * h), n, amount, 0.0001, sc)
        np.savez(target / f"m{i}.npz", scales=sc, gains=table)
    print(out, len(x), len(xp), flush=True)


if __name__ == "__main__":
    for name in sys.argv[5:]:
        out = sys.argv[1] + name
        collect(out, name, *map(int, sys.argv[2:5]))
        identify(out)
