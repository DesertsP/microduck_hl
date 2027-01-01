import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import ctypes as ct

import numpy as np

from .build import compile_c
from .simulator import HERE, Sim
from .trylocal import load


def pack(model="sen11", opts=None, stand=None, base="runs/teach-40000"):
    src = load(model[3:], prefix=model[:3], root=base)
    a, b = map(int, src[:2])
    cfg = np.zeros(96)
    cfg[:10] = [a, b, 1, 0.18, 3.0, 0.18, 1.0, 0.03, 0.012, 0.9]
    if stand is not None:
        cfg[10] = 1
        cfg[64 : 64 + len(stand)] = stand
    if opts is not None:
        cfg[2 : 2 + len(opts)] = opts
    table = src[116:].reshape(a + b, -1)
    return np.r_[
        cfg,
        src[64:116],
        table[:a, :52].ravel(),
        table[:a, 52:].ravel(),
        table[a:, :52].ravel(),
        table[a:, 52:].ravel(),
    ]


def build(source="hybrid.c"):
    return ct.CDLL(
        str(compile_c(HERE / source, extra=[HERE / "quiet.h", HERE / "linear.h"]))
    ).control


class Rig:
    def __init__(self, source="hybrid.c"):
        self.sim = Sim()
        self.ctrl = build(source)

    def trial(self, p, seed, x, alt=False, profile="export", stopx=0):
        self.sim.reset(seed, seed % 4, profile, alt=alt)
        return self.sim.run(self.ctrl, x, p, stopx=stopx)
