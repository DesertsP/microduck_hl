"""Independent stationary ten-minute validation with reset-free contact diagnostics."""

import numpy as np

from .panel import hist


def poses(group):
    if group != "quiet03":
        raise KeyError(group)
    cfg = {"hold01_35": np.r_[hist("hold01", 35), np.zeros(10)]}
    for i in [14, 16, 19, 25, 27, 29, 33, 38, 48, 61, 68, 71, 74, 75]:
        p = np.r_[hist("quiet03", i), np.zeros(10)]
        if not any(np.array_equal(q, p) for q in cfg.values()):
            cfg[f"quiet03_{i}"] = p
    return cfg
