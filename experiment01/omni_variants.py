"""Compare sign-normalized side-stepping, body-command gains and stride entry."""

import ctypes as ct
import hashlib
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from . import omni
from .build import CACHE, compile_c
from .simulator import HERE, Sim, deadline


def source():
    f = (HERE / "omni.c").read_text().replace("API int control(", "static int plain(")
    f = f.replace("-.34,.34", "-p[15],p[15]")
    f = f.replace(
        "double turn=omega",
        """if(fabs(vy)>.025 && fabs(vx)<.02)tx+=p[17];
    if(fabs(vy)>.025 && vx<-.025)tx-=p[18];
    if(walk && s[2]<=10. && fabs(vx)<.02)tx+=p[16]*(11.-s[2])*.1;
    double turn=omega""",
    )
    return f + "\n" + (HERE / "reflect.c").read_text()


def build():
    data = source()
    for name in ["linear.h", "hold.h", "quiet.h"]:
        data = data.replace(f'#include "{name}"', (HERE / name).read_text())
    data = data.encode()
    c = CACHE / ("omniB-" + hashlib.sha256(data).hexdigest()[:12] + ".c")
    if not c.exists():
        tmp = c.with_suffix(f".{os.getpid()}.tmp")
        tmp.write_bytes(data)
        try:
            tmp.rename(c)
        except FileExistsError:
            tmp.unlink()
    return ct.CDLL(
        str(compile_c(c, extra=[HERE / "linear.h", HERE / "quiet.h", HERE / "hold.h"]))
    ).control


def variant(i, mirror, lat_gain=2.45, edge=0.398, onset=0.0, trim=-0.025):
    p = omni.parameters(i)
    p[2:14] = 0.39, 1.36, 1.66, lat_gain, 1.30, 0.15, 2.5, 0.012, 0.16, 0.24, 0.065, 1.0
    p[14:19] = mirror, edge, onset, trim, 0.033
    return p


def choices(group):
    if group == "lateral":
        out = {}
        for i in [0, 1, 2, 3, 4, 5]:
            for j, (mirror, gain, edge, boost, trim) in enumerate(
                [
                    (0, 2.45, 0.4, 0.0, -0.025),
                    (1, 2.45, 0.4, 0.0, -0.025),
                    (1, 2.75, 0.435, 0.09, -0.045),
                    (0, 2.75, 0.435, 0.09, -0.045),
                    (1, 2.20, 0.36, -0.08, 0.0),
                ]
            ):
                out[f"{i}_{j}"] = variant(i, mirror, gain, edge, boost, trim)
        return out
    from .branches import omnidirectional

    return omnidirectional(group)


def init(group):
    omni.s = Sim()
    omni.fn = build()
    omni.cfg = choices(group)


def run(out, group, first, n, jobs):
    base = Path("runs") / out
    base.mkdir(exist_ok=False)
    cfg = choices(group)
    (base / "params.json").write_text(
        json.dumps({k: v[:96].tolist() for k, v in cfg.items()}, indent=1)
    )
    labels = (
        [*omni.SINGLE, *omni.MULTI]
        if group != "lateral"
        else ["back", "left", "right", "mixL", "mixR", "lateral", "blend"]
    )
    args = [
        (name, i, k) for i in range(first, first + n) for name in labels for k in cfg
    ]
    rows = []
    t = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(group,)) as pool,
        (base / "stats.jsonl").open("x") as f,
    ):
        for j, row in enumerate(pool.map(omni.evaluate, args, chunksize=2)):
            f.write(json.dumps(row) + "\n")
            rows.append(row)
            if (j + 1) % 2048 == 0:
                deadline()
                f.flush()
                print(j + 1, len(args), round(time.monotonic() - t, 1), flush=True)
    (base / "summary.json").write_text(json.dumps(omni.summary(rows), indent=1))
    print("done", len(args), round(time.monotonic() - t, 1), flush=True)


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], *map(int, sys.argv[3:]))
