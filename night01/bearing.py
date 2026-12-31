"""Engineering audit of standing contacts. Extra channels never enter the policy."""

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
from .drive_engine import Bench, source
from .drives import cases, configure, summarize
from .pace import make
from .program import compile_program
from .score import assess, support, switches
from .simulator import Sim, deadline, inputs


class Audit(Bench):
    def __init__(self):
        src = source().replace(
            "static int tick;",
            "static int tick; static double *feet; API void bindfeet(double*x){feet=x;}",
        )
        old = "    o[15]=status;"
        if src.count(old) != 1:
            raise ValueError
        code = """    for(int side=0;side<2;side++){
            int body=(int)c->feet[side];
            for(i=0;i<3;i++)feet[t*6+side*3+i]=d->geom_xpos[body*3+i];
        }
"""
        src = src.replace(old, code + old).encode()
        name = CACHE / ("bearing-" + hashlib.sha256(src).hexdigest()[:12] + ".c")
        if not name.exists():
            tmp = name.with_suffix(f".{os.getpid()}.tmp")
            tmp.write_bytes(src)
            try:
                tmp.rename(name)
            except FileExistsError:
                tmp.unlink()
        Sim.__init__(self, compile_c(name, True))
        self.lib.attach.argtypes = [ct.c_void_p] * 4
        self.lib.attach.restype = None
        self.lib.bindfeet.argtypes = [ct.c_void_p]
        self.lib.bindfeet.restype = None

    def bind(self, *args):
        super().bind(*args)
        self.xyz = np.zeros((len(args[-1]), 2, 3))
        self.lib.bindfeet(self.xyz.ctypes.data)


def diagnostics(y, feet, h):
    k = len(y)
    feet = feet[:k, :, :2]
    loaded = y[:, 7:9] > 0.2
    path = y[:, 11:13] * loaded
    delta = np.diff(feet, axis=0)
    loaded_delta = loaded[1:] & loaded[:-1]
    dist = np.linalg.norm(delta, axis=2)
    command = np.abs(np.diff(y[:, 64:78], axis=0))
    windows = (np.arange(k) - 250) % 500
    pushes = (np.arange(k) >= 250) & (windows < 90)
    return dict(
        loaded_frames=loaded.sum(0).tolist(),
        load_switches=np.count_nonzero(np.diff(loaded, axis=0), axis=0).tolist(),
        support_switches=switches(support(y)),
        path=path.sum(0).tolist(),
        push_path=path[pushes].sum(0).tolist(),
        quiet_path=path[~pushes].sum(0).tolist(),
        foot_net=(feet[-1] - feet[0]).tolist(),
        foot_max=np.linalg.norm(feet - feet[:1], axis=2).max(0).tolist(),
        foot_center_travel=(dist * loaded_delta).sum(0).tolist(),
        quiet_command_rms=float(
            np.sqrt((command[~pushes[1:] & (np.arange(1, k) > 100)] ** 2).mean())
        )
        if k > 110
        else None,
        max_delta=float(command.max(initial=0)),
        force_max=y[:, 7:9].max(0).tolist(),
        force_mean=y[:, 7:9].mean(0).tolist(),
        **summarize(y, h),
    )


def init(spec):
    global s, ctrl, poses, grid
    s = Audit()
    ctrl = ct.CDLL(str(compile_program())).control
    poses = {
        key: make(standing=(key.split("-")[0], int(key.split("-")[1])))
        for key in spec
        if key != "onnx"
    }
    grid = cases()


def evaluate(arg):
    name, seed, world = arg
    x, _ = inputs(seed, "stand", 0.0)
    h = configure(s, seed, grid[world], len(x))
    y = s.run("onnx" if name == "onnx" else ctrl, x, poses.get(name))
    foot = s.xyz[: len(y)]
    if not np.allclose(foot[:, :, 0], y[:, 13:15], rtol=0, atol=1e-10):
        raise ValueError("foot logging mismatch")
    return dict(
        name=name,
        task="stand",
        seed=seed,
        case=world,
        compliance=s.c.compliance[0],
        **assess(y, "stand"),
        **diagnostics(y, foot, h),
    )


def run(out, first, n, jobs, spec, modes):
    base = Path("runs") / out
    base.mkdir(exist_ok=False)
    t = time.monotonic()
    args = [(k, i, w) for i in range(first, first + n) for w in modes for k in spec]
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(spec,)) as pool,
        (base / "stats.jsonl").open("x") as f,
    ):
        for j, r in enumerate(pool.map(evaluate, args)):
            f.write(json.dumps(r) + "\n")
            if (j + 1) % 64 == 0:
                deadline()
                f.flush()
                print(j + 1, len(args), round(time.monotonic() - t, 1), flush=True)
    print("done", len(args), round(time.monotonic() - t, 1), flush=True)


if __name__ == "__main__":
    run(sys.argv[1], *map(int, sys.argv[2:5]), sys.argv[5].split(","), sys.argv[6:])
