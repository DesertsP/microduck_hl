"""Increase off-axis rollouts, sign reversals and the set of brake transitions."""

import sys
import numpy as np
from . import omni_data as base


def twist(r, k):
    s = r.choice([-1, 1])
    if k == 0:
        return [-r.uniform(0.21, 0.36), r.uniform(-0.04, 0.04), 0]
    if k == 1:
        return [
            r.uniform(-0.06, 0.06),
            s * r.uniform(0.25, 0.45),
            r.uniform(-0.23, 0.23),
        ]
    if k == 2:
        return [r.uniform(-0.07, 0.03), 0, s * r.uniform(0.64, 1.8)]
    if k == 3:
        return [r.uniform(-0.35, 0.3), 0, s * r.uniform(0.55, 1.5)]
    if k == 4:
        return [0, s * r.uniform(0.15, 0.38), r.uniform(-1.45, 1.45)]
    if k == 5:
        return [r.uniform(-0.35, 0.3), s * r.uniform(0.15, 0.38), 0]
    if k == 6:
        return [
            -r.uniform(0.15, 0.3),
            s * r.uniform(0.12, 0.29),
            r.uniform(-1.55, 1.55),
        ]
    return [r.uniform(-0.35, 0.35), r.uniform(-0.42, 0.42), r.uniform(-1.9, 1.9)]


original = base.sample


def sample(i):
    return original(i + 110000)


base.sample = sample
base.twist = twist
if __name__ == "__main__":
    base.run(sys.argv[1], *map(int, sys.argv[2:]))
