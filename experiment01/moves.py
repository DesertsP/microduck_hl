"""Symmetric pose primitives, bounded pitch feedback and reversible kicking.
These are design poses in radians, not timed teacher commands."""

import json
from pathlib import Path

import numpy as np

from .panel import hist
from .skills import base

NEUTRAL = [0.01, -0.115, 0.09, -0.02, 0.032, -0.08, 0.27]
SEAT = [0.02, 0.05, -0.03, 1.22, -0.29, -0.05, 0.0]
CROUCH = [0.015, -0.03, 0.02, 0.81, -0.19, -0.06, 0.08]
REACH = [0.23, 0.028, -0.40, 0.48, 0.7, -1.57, -0.65]
FOLD = [0.09, -0.10, -0.38, 1.1, 0.55, -0.7, -1.22]


def layout(name):
    if name == "sitstand":
        return [
            NEUTRAL,
            [0.03, -0.12, 0.04, 0.73, -0.18, -0.23, 0.03],
            SEAT,
            SEAT,
            SEAT,
            SEAT,
            [0.04, 0, 0.04, 0.6, -0.15, -0.16, 0.18],
            NEUTRAL,
            NEUTRAL,
            NEUTRAL,
            NEUTRAL,
            NEUTRAL,
        ], [0, 1, 2, 2, 2, 2, 3, 4, 4, 4, 4, 4]
    if name == "crouch":
        return [NEUTRAL, CROUCH, CROUCH, CROUCH, CROUCH, NEUTRAL, NEUTRAL], [
            0,
            1,
            2,
            2,
            2,
            3,
            3,
        ]
    if name == "ground_pick":
        return [
            [0.16, -0.045, -0.19, 0.36, 0.57, -0.75, -0.11],
            REACH,
            REACH,
            REACH,
            REACH,
            [0.14, -0.05, -0.14, 0.26, 0.44, -0.64, -0.18],
            NEUTRAL,
            NEUTRAL,
        ], [0, 1, 2, 2, 2, 3, 4, 4]
    if name == "idle_chest":
        a = np.array(NEUTRAL) + [0, 0, -0.095, 0, 0.09, -0.12, -0.07]
        b = np.array(NEUTRAL) + [0, 0, 0.095, 0, -0.09, 0.12, 0.07]
        return [a, b, a, b, a, b, NEUTRAL], [0, 1, 0, 1, 0, 1, 2]
    if name == "hop_stable":
        c = [0.006, -0.08, 0.02, 0.75, -0.21, -0.08, 0.15]
        a = [0.006, -0.095, 0.05, -0.48, 0.05, 0.06, 0.18]
        return [c, c, c, a, a, NEUTRAL, c, NEUTRAL, NEUTRAL, NEUTRAL], [
            0,
            0,
            0,
            1,
            1,
            2,
            3,
            4,
            4,
            4,
        ]
    if name == "roulade":
        a = [
            [0.03, 0, -0.93, 0.80, 0.23, 0.56, 0.34],
            [0.01, -0.08, -1.02, 0.67, 0.54, -0.22, 0.95],
            [0.15, -0.02, -0.97, 0.98, 0.66, -0.15, 0.44],
            FOLD,
            FOLD,
            [0.1, 0.0, 0.1, 0.62, 0.48, -0.9, -1.6],
            [0.04, 0.07, 0.7, 0.24, 0.27, -1.1, -1.82],
            [0.01, -0.14, 0.69, 0.32, 0.3, -1.14, -1.55],
            [0.02, -0.1, -0.05, 0.14, 0.02, -0.28, -0.94],
            NEUTRAL,
        ]
        return a, list(range(len(a)))
    if name.startswith("kick"):
        a = [
            [
                0.02,
                -0.12,
                -0.44,
                0.55,
                0.12,
                -0.11,
                0.09,
                -0.01,
                0.11,
                -0.13,
                -0.1,
                0.12,
            ],
            [
                0.03,
                -0.10,
                -0.12,
                -0.39,
                0.21,
                -0.12,
                0.19,
                -0.01,
                0.11,
                -0.23,
                -0.07,
                0.06,
            ],
            [0.01, -0.09, 0.1, -0.03, 0.03, -0.1, 0.23, -0.01, 0.1, -0.15, 0.0, 0.01],
            [*NEUTRAL, *(-np.array(NEUTRAL[:5]))],
        ]
        return [*a, a[-1]], [0, 1, 2, 3, 3]
    raise KeyError(name)


def design(name):
    arr, ids = layout(name)
    points = np.array([arr[ids.index(i)] for i in sorted(set(ids))])
    scales = np.tile(
        [0.04, 0.041, 0.117, 0.139, 0.10, 0.13, 0.14]
        + ([0.04, 0.04, 0.105, 0.119, 0.09] if name.startswith("kick") else []),
        (len(points), 1),
    )
    scales[-1] *= 0.3
    gains = [-0.14, -0.009, 0.08, 0.005, -0.21, -0.016, 0.16, 0.008, 0.32, 0.019]
    width = [0.24, 0.021, 0.20, 0.019, 0.26, 0.026, 0.19, 0.017, 0.32, 0.023]
    low = np.array(
        [
            -0.41,
            -0.275,
            -1.07,
            -1.51,
            -1.62,
            -1.87,
            -1.86,
            -0.5,
            -0.44,
            -1.95,
            -1.54,
            -0.745,
        ][: points.shape[1]]
    )
    high = np.array(
        [0.50, 0.44, 1.95, 1.54, 0.745, 0.66, 1.17, 0.41, 0.275, 1.07, 1.51, 1.62][
            : points.shape[1]
        ]
    )
    gain_lim = np.tile([[-1.6, 1.6], [-0.13, 0.13]], (5, 1))
    lim = np.vstack([np.tile(np.column_stack((low, high)), (len(points), 1)), gain_lim])
    return np.r_[points.ravel(), gains], np.r_[scales.ravel(), width], lim


def params(name, v=None):
    if v is None:
        v = design(name)[0]
    _, ids = layout(name)
    a = np.asarray(v[:-10]).reshape(max(ids) + 1, -1)[ids]
    p = base(name, len(ids))
    p[3] = (
        0.38
        if name in ("roulade", "hop_stable")
        else 0.285
        if name.startswith("kick")
        else 0.135
    )
    p[4] = float(name == "kick_right")
    p[8:18] = v[-10:]
    z = p[64:].reshape(-1, 14)
    z[:, :7] = a[:, :7]
    z[:, 9:] = a[:, 7:] if a.shape[1] == 12 else -a[:, :5]
    return p


def panel(group):
    if group == "initial":
        return {
            name: {"first": params(name)}
            for name in [
                "sitstand",
                "crouch",
                "idle_chest",
                "ground_pick",
                "kick_left",
                "kick_right",
                "hop_stable",
                "roulade",
            ]
        }
    out = {}
    for d in group.split(","):
        rows = [
            json.loads(l)
            for l in (Path("runs") / d / "history.jsonl").read_text().splitlines()
        ]
        name = rows[0]["skill"]
        top = sorted(rows, key=lambda r: r["loss"])[:7]
        k = out.setdefault(name, {})
        for r in top + rows[-13::3]:
            g = r["gen"]
            k[f"{d}_{g}"] = params(name, hist(d, g))
    return out
