"""Maintainers only. Export the independent load3-2 seated fixture, never poses.

The packaged seated action does not use this fixture as its controller.
It establishes the initial condition for the from_seated trial only.
"""
import argparse
import hashlib
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
GAIN_SHA = "78dc5bf34db8aade1b72f16b538832c8e6f4e91ec8e27b961c1475b121aa19ce"


def export(archive):
    if hashlib.sha256(archive.read_bytes()).hexdigest() != GAIN_SHA:
        raise ValueError("Expected the original gains01sitstand/m3.npz")
    # step0_3_1 shares the base, hold01_35 and load*-2 gains configuration.
    # Reset its three transition parameters before installing the m3 table.
    package = HERE.parent / "night01" / "release" / "night01_main"
    p = np.fromfile(package / "constants.bin", dtype="<f8")
    start = int(p[int(p[5])])
    base = p[start:start + 64].copy()
    base[29:32] = 0.0
    with np.load(archive, allow_pickle=False) as source:
        table = source["gains"]
        gains = np.r_[base, len(table), np.zeros(95), source["scales"],
                      table[:, :52].ravel(), table[:, 52:].ravel()].astype("<f8")
    if not np.isfinite(gains).all() or gains.size != 100052:
        raise ValueError("Unexpected prefix layout")
    print(hashlib.sha256(gains).hexdigest())
    gains.tofile(HERE / "seat.bin")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("archive", type=Path)
    export(cli.parse_args().archive)
