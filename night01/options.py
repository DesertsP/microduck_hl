"""Development-only candidate assembly."""

from pathlib import Path

import numpy as np

from .hybrid import pack
from .panel import hist


def poly(
    name="0-0.01",
    model="sen11",
    config=(1, 1, 3, 10, 0.025, 0.023),
    pose=("quiet02", 86),
    root="runs/nav01",
):
    p = pack(model, stand=hist(*pose))
    if name:
        with np.load(Path(root) / f"coef{name}.npz") as a:
            p[11:18] = [len(a["scale"]), *config]
            return np.r_[p, a["scale"], a["bias"][1:], a["coef"][:, 1:].ravel()]
    return p


def library(name):
    if name == "position":
        test = {"baseline": poly(None)}
        for k in ["0-0.01", "1-0.001", "2-0.001"]:
            for j, (h, g, u, v) in enumerate(
                [
                    (0.0, 1, 4.0, 10.0),
                    (1.0, 1, 4.0, 10.0),
                    (0.78, 1, 6.0, 3.0),
                    (1.0, 0.88, 8.0, 8.0),
                ]
            ):
                p = poly(k, config=(h, g, u, v, 0.018, 0.027))
                test[f"{k}-{j}"] = p
        return "nav.c", test, [("long", 0.16), ("long", 0.20)]
    raise KeyError(name)
