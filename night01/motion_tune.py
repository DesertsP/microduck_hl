"""Matched candidates for turning transients, braking and whole-body control."""

from pathlib import Path

import numpy as np

from . import combined_tune, rescue_tune, seven, unified
from .panel import hist


def transplant(p, idx):
    q = p[:96].copy()
    root = Path("runs/allaxis01")
    w = np.load(root / f"walk{idx}.npz")
    b = np.load(root / f"idle{idx}.npz")
    assert np.array_equal(w["scales"], b["scales"])
    payload = [q, w["scales"]]
    for i, model in enumerate((w, b)):
        a = model["gains"]
        q[i] = len(a)
        payload.extend([a[:, :52].ravel(), a[:, 52:].ravel()])
    q[42:46] = 0.0
    return np.concatenate(payload)


def choose(label, back="land05_44", idle=None):
    if label == "prev":
        p = seven.baseline()
    elif label.startswith("t"):
        i, j = map(int, label[1:].split("-"))
        p = combined_tune.candidate(
            8,
            -1 if j < 2 else 7,
            0.012 if j == 1 else 0.008,
            0 if j == 1 else 0.003,
            0.0,
        )
        k = int(p[1])
        p = np.r_[p[:k], transplant(p[k:], i)]
    else:
        i, j = map(int, label.split("-"))
        mode, g, q, w = (
            (-1, 0.008, 0.003, 1.0),
            (-1, 0.012, 0.0, 1.0),
            (7, 0.012, 0.0, 0.36),
            (7, 0.012, 0.0, 1.0),
            (-1, 0.008, 0.003, 0.0),
            (-1, 0.008, 0.003, 0.36),
            (-1, 0.012, 0.0, 0.36),
            (-1, 0.008, 0.003, 0.36),
            (-1, 0.012, 0.0, 0.36),
        )[j]
        p = combined_tune.candidate(i, mode, g, q, w)
        k = int(p[1])
        if j >= 7:
            p[k + 30 : k + 32] = 0.42, -0.031
    p[8:400] = unified.recovery(back)
    if idle:
        d, g = idle.split("_")
        a = hist(d, int(g))
        assert len(a) == 27
        for offset in map(int, p[:2]):
            p[offset + 64 : offset + 91] = a
    return p


def designs(group):
    if group == "transition":
        labels = ["8-0", "8-1", "8-2", "11-0", "11-1", "11-2"] + [
            f"t{i}-{j}" for i in range(8) for j in range(2)
        ]
    elif group == "reverse":
        labels = [f"{i}-{j}" for i in [8, 11] for j in range(9)]
    else:
        labels = group.split(",")
    f = rescue_tune.build()
    return {k: (f, choose(k)) for k in labels}
