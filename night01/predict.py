"""Full-controller development builds. No ground truth, timing labels or teacher input."""

from . import direction, seven, unified
from .simulator import HERE


def source():
    a = unified.source()
    anchor = a.index("/* Portable 50 Hz")
    assert a[anchor:].count("result=steer(") == 1
    return (
        a[:anchor]
        + (HERE / "predict.c").read_text()
        + "\n"
        + a[anchor:].replace("result=steer(", "result=guarded_turn(")
    )


def build():
    return direction.library(source(), "predict").control


def configs():
    return {
        "current": [],
        "g4": [0.004, 0, 0.045, 1],
        "g9": [0.009, 0, 0.045, 1],
        "g15": [0.015, 0, 0.045, 1],
        "q2": [0, 0.002, 0.045, 1],
        "q6": [0, 0.006, 0.045, 1],
        "both": [0.008, 0.003, 0.045, 1],
        "risk": [0.013, 0.004, 0.07, 0],
        "early": [0.012, 0.003, 0.052, 0.15],
        "phase": [0, 0, 0.055, 0, 0, 0, 5, 3],
        "phase2": [0, 0, 0.06, 0, 0, 0, 2, 4],
        "extra": [0, 0, 0.06, 0, 0, 0, 0, 0, 6, 0.095],
        "restart": [0, 0, 0.06, 0, 0.48, 0.048],
        "shorten": [0, 0, 0.06, 0, 0.44, 0],
        "damped": [
            0,
            0,
            0.058,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            1,
            -0.22,
            0.10,
            -0.48,
            0.45,
            -0.28,
        ],
        "damped2": [
            0,
            0,
            0.058,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            1,
            0.22,
            -0.10,
            0.48,
            -0.45,
            0.28,
        ],
    }


def cfg(name="current"):
    p = seven.baseline()
    q = p[int(p[1]) :]
    a = configs()[name]
    q[26 : 26 + len(a)] = a
    return p
