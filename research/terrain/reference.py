"""Offline q09 and optional velstand references for the terrain experiments.

Run from the repository root with the locked sim dependencies. Add the baseline
extra only for --model. The optional --pinned check reads two source artifacts
from a local directory and never executes them or records their location.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

from sim.frozen_env import PROFILES, inputs
from sim.native import Runtime, checked, verify


def profile(actor: str) -> str:
    """The C policy supplies raw targets, like the unfiltered ONNX export."""
    return "execution" if actor == "execution" else "export"


def runtime(model: str | Path | None = None) -> Runtime:
    """Use Runtime's authenticated, optional CPU model, once per worker."""
    rt = Runtime(None if model is None else Path(model))
    if PROFILES["export"] != (1, 1, 1) or PROFILES["execution"] != (1, 0.5, 0.7):
        raise RuntimeError("velstand profile differs from the frozen contract")
    return rt


def verify_pinned(directory: Path) -> dict[str, str]:
    """Source identity only. This cannot authenticate the board or its runtime."""
    hashes = verify()[1]["sha256"]
    result = {}
    for name in ("controller.c", "constants.bin"):
        checked(directory / name, hashes[name])
        result[name] = hashes[name]
    return result


def smoke(model=None):
    """Check three implementations against the stock sim entry at a new seed."""
    import numpy as np
    from sim.__main__ import evaluate

    rt = runtime(model)
    case = dict(seed=8050001, family=1, task="short", vx=0.2)
    expected = evaluate(rt, case)
    x, _ = inputs(case["seed"], case["task"], case["vx"], noise=True)
    hashes = {}
    for actor in reversed(rt.policies):
        rt.sim.reset(case["seed"], case["family"], profile(actor))
        y = rt.sim.run(rt.policies[actor], x, rt.params)
        if not np.isfinite(y).all() or np.any(y[:, 15].astype(int) & 16):
            raise RuntimeError(f"{actor} returned invalid output")
        hashes[actor] = hashlib.sha256(y).hexdigest()
        if hashes[actor] != expected[actor]["trajectory"]:
            raise RuntimeError(f"{actor} trajectory differs from sim")
    result = {"case": case, "trajectories": hashes}
    if model is not None:
        if hashes["execution"] == hashes["export"]:
            raise RuntimeError("filtered and unfiltered trajectories unexpectedly identical")
        result["velstand_sha256"] = verify()[2]["model/policy.onnx"]
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, help="local velstand ONNX file")
    parser.add_argument("--pinned", type=Path, action="append", default=[])
    args = parser.parse_args()
    matches = [verify_pinned(path) for path in args.pinned]
    print(json.dumps({"verified_pins": matches, **smoke(args.model)}, indent=2))
