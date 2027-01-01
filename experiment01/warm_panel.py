"""Compare complete kick controllers at three entry points, with no runtime label."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys
import numpy as np
from . import kick_exit as e, warm_strike, skill_select, coast, ball_follow


def choices(variants):
    if variants == "warm":
        keys = [k for _, k, _ in skill_select.shortlist("warmkick01", 7)]
        return [
            "incumbent",
            "long",
            "joint",
            "kick",
            *keys,
            *(k + ":7" for k in keys[:3]),
        ]
    return variants.split(",")


def select(name, label):
    key, *tail = label.split(":")
    if key.startswith("warmkick"):
        p = warm_strike.load(name, key)
    else:
        p = ball_follow.load(name, "ball01_61" if name == "kick_left" else "ball01_84")
        if key != "incumbent":
            e.params(p, 7)
        if key in ("joint", "kick"):
            p = np.r_[p[:134], coast.gains(key + "1")]
    if tail:
        e.params(p, int(tail[0]))
    return p


setup = e.init
original = e.trial


def init(folder, variants):
    global params
    setup(folder, "0")
    params = {}
    for name, slot in (("kick_left", 5), ("kick_right", 6)):
        start = int(e.packet[int(e.packet[5]) + slot - 1])
        stop = int(e.packet[int(e.packet[5]) + slot])
        params[name] = [
            (label, start, select(name, label)) for label in choices(variants)
        ]
        assert all(len(p) <= stop - start for label, j, p in params[name])


def item(arg):
    i, prior, ball, name, w = arg
    out = []
    for label, start, p in params[name]:
        e.packet[start : start + len(p)] = p
        (r,) = original(arg)
        r.update(label=label, both=r["success"] and r["effective"])
        out.append(r)
    return out


if __name__ == "__main__":
    e.init = init
    e.trial = item
    e.run(*sys.argv[1:4], *map(int, sys.argv[4:7]), sys.argv[7])
