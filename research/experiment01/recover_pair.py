"""Match rise hypotheses inside the unified safety loop and with fixed joint reserves."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys
from pathlib import Path
import numpy as np
from . import getup_grid as g, unified, frozen


def init(folder):
    path = Path(folder)
    g.sim = g.Rise()
    g.fn = frozen.test_library(path).simulate_guard
    base = np.fromfile(path / "constants.bin", dtype="<f8")
    g.packets = {}
    for key in ("land05_44", "land06_54", "land06_95"):
        p = np.r_[base, np.full(500, 127.0)]
        p[3] = len(base)
        p[8:400] = unified.recovery(key)
        g.packets[key] = p


if __name__ == "__main__":
    g.init = init
    g.run(*sys.argv[1:4], *map(int, sys.argv[4:]))
