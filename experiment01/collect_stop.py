"""Recovering stance after kicks and command edges. Offline teacher queried
on exact candidate history, with matching previous raw targets. No privileged inputs."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json, time, sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
from . import kick_exit as kick, transfer
from .simulator import Onnx, deadline


def init(folder):
    global teacher
    kick.init(folder, "0")
    transfer.init("11-1:5,8-0:5")
    teacher = Onnx()


def one(i):
    r = np.random.default_rng([i, 661912])
    w = str(
        r.choice(
            [
                "nominal",
                "nominal",
                "jitter",
                "lowSagFloor",
                "RLegWeak",
                "LLoadWeak",
                "ankleMount-1",
                "ankleMount+1",
                "mixedFault",
                "joint_mix",
            ]
        )
    )
    if r.random() < 0.45:
        s = kick.sim
        slot = int(r.integers(5, 7))
        prior = int(r.choice([0, 350, 650], p=[0.35, 0.5, 0.15]))
        x, h = s.prepare(i, "pre" + str(prior), w)
        if prior == 650:
            x[50:200, 0] = 0.16
        if prior:
            x[prior - 300 : prior - 200, 0] = 1.0
        kick.packet[3] = prior * 10 + slot
        y = s.run(kick.f, x, kick.packet)
        begin = prior + 62
        kind = "kick"
    else:
        s = transfer.sim
        kind = str(
            r.choice(
                [
                    "v16",
                    "v12",
                    "v20",
                    "back",
                    "mixR",
                    "mixL",
                    "right",
                    "cw",
                    "pivot",
                    "blend",
                ]
            )
        )
        if kind.startswith("v"):
            n = int(r.integers(115, 290))
            x, _ = transfer.inputs(i, n + 100, 0.0)
            x[50:n, 0] = int(kind[1:]) * 0.01
        else:
            x, _, _ = transfer.task(i, kind)
        begin = len(x) - 100
        if r.random() < 0.24:
            a = r.random() * 2 * np.pi
            j = begin + int(r.integers(-17, 9))
            x[j : j + 5, 7:9] = r.uniform(0.4, 1.1) * np.array([np.cos(a), np.sin(a)])
        transfer.setup(s, i, transfer.worlds[w], w, x)
        f, p = transfer.actors["11-1:5" if i % 2 else "8-0:5"]
        y = s.run(f, x, p)
    end = min(len(y), begin + 72)
    buf = np.zeros((72, 66), dtype="f")
    for j in range(begin, end):
        a = j - begin
        if y[j, 15] >= 2 or abs(y[j, 21]) < 0.87:
            break
        o = np.zeros(61, dtype="f")
        o[:34] = y[j, 16:50]
        o[34:48] = y[j - 1, 50:64]
        buf[a, :48] = o[:48]
        buf[a, 51] = 1.0
        buf[a, 52:] = teacher(o)
    return [i, kind, w, begin, len(y), int(buf[:, 51].sum())], buf


def run(key, folder, first, n, jobs):
    root = Path("runs") / key
    root.mkdir(exist_ok=False)
    a = np.lib.format.open_memmap(
        root / "samples.npy", mode="w+", shape=(n, 72, 66), dtype="f"
    )
    rows = []
    t = time.monotonic()
    with ProcessPoolExecutor(jobs, initializer=init, initargs=(folder,)) as pool:
        for j, (r, b) in enumerate(pool.map(one, range(first, first + n), chunksize=3)):
            rows.append(r)
            a[j] = b
            if j % 256 == 0:
                deadline()
                print(j, n, round(time.monotonic() - t, 1), flush=True)
    a.flush()
    (root / "collect.json").write_text(json.dumps(rows))


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:]))
