"""Braking, speed bounds and lateral command conditioning. Omni development only."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import ctypes as ct
import hashlib
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from . import omni, omni_variants
from .build import CACHE, compile_c
from .simulator import HERE, Sim, deadline


def source():
    return (
        omni_variants.source().replace("API int control(", "static int reflected(")
        + "\n"
        + (HERE / "direction.c").read_text()
    )


def library(data, key):
    data = data.encode()
    c = CACHE / (key + "-" + hashlib.sha256(data).hexdigest()[:15] + ".c")
    if not c.exists():
        tmp = c.with_suffix(f".{os.getpid()}.tmp")
        tmp.write_bytes(data)
        try:
            tmp.rename(c)
        except FileExistsError:
            tmp.unlink()
    return ct.CDLL(str(compile_c(c)))


def build():
    data = source()
    for name in ("linear.h", "hold.h", "quiet.h"):
        data = data.replace(f'#include "{name}"', (HERE / name).read_text())
    return library(data, "dir").control


def params(
    model,
    mirror=1,
    lat=2.33,
    edge=0.376,
    reverse=1.66,
    entry=0.0,
    brake=5,
    brake2=0,
    limit=0.072,
    spin=-0.027,
    launch=0,
    damp=1.0,
):
    root = "runs/omni01" if model < 6 else "runs/omni02"
    p = omni.parameters(model % 6, root=root)
    p[2:14] = 0.39, 1.36, reverse, lat, 1.30, 0.15, 2.5, 0.012, 0.16, 0.24, 0.065, 1.0
    p[14:19] = mirror, edge, entry, -0.025, 0.018
    p[19:26] = brake, brake2, limit, spin, 8.0, launch, damp
    return p


def designs(group):
    if group == "braking":
        for i in [1, 4, 5, 6, 7, 8, 9, 10, 11]:
            for j, (t, t2, lim, damp) in enumerate(
                [
                    (0, 0, 0, 1.0),
                    (4, 2, 0.08, 1.0),
                    (8, 4, 0.05, 1.0),
                    (9, 0, 0.08, 0.6),
                    (13, 3, 0.06, 0.45),
                    (0, 0, 0.06, 1.0),
                ]
            ):
                yield f"{i}-{j}", params(i, brake=t, brake2=t2, limit=lim, damp=damp)
    elif group == "launch":
        for i in [1, 4, 5, 6, 7, 8, 9, 10, 11]:
            for j, (edge, entry, launch) in enumerate(
                [
                    (0.37, 0.0, 0.0),
                    (0.4, -0.12, 0.0),
                    (0.41, 0.16, 0.0),
                    (0.38, 0.0, 0.135),
                    (0.405, 0.0, -0.112),
                    (0.38, 0.0, 0.21),
                ]
            ):
                yield (
                    f"{i}-{j}",
                    params(i, lat=2.5, edge=edge, entry=entry, launch=launch),
                )
    else:
        from .twist_finalists import variants

        yield from variants(group)


def init(group):
    omni.s = Sim()
    omni.fn = build()
    omni.cfg = dict(designs(group))


def run(out, group, first, n, jobs):
    root = Path("runs") / out
    root.mkdir(exist_ok=False)
    cfg = dict(designs(group))
    (root / "params.json").write_text(
        json.dumps({k: v[:96].tolist() for k, v in cfg.items()}, indent=1)
    )
    labels = {
        "braking": ["back", "mixR", "blend", "reverse", "cw"],
        "launch": ["left", "right", "lateral", "mixL", "ccw"],
    }.get(group, [*omni.SINGLE, *omni.MULTI])
    args = [
        (name, i, k) for i in range(first, first + n) for name in labels for k in cfg
    ]
    del cfg
    t = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(group,)) as pool,
        (root / "stats.jsonl").open("x") as f,
    ):
        for j, row in enumerate(pool.map(omni.evaluate, args, chunksize=3)):
            f.write(json.dumps(row) + "\n")
            if (j + 1) % 2048 == 0:
                deadline()
                f.flush()
                print(j + 1, len(args), round(time.monotonic() - t, 1), flush=True)
    rows = [json.loads(s) for s in (root / "stats.jsonl").read_text().splitlines()]
    (root / "summary.json").write_text(json.dumps(omni.summary(rows), indent=1))
    print("done", len(args), time.monotonic() - t, flush=True)


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:]))
