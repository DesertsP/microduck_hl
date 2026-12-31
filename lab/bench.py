"""Run development comparisons only. Endpoints are diagnostic, not release gates."""

import argparse
import csv
import json
import platform
import subprocess
from dataclasses import asdict
from pathlib import Path

import mujoco as mj
import numpy as np
import onnxruntime as ort

from .assets import ROOT, digest, verify
from .policy import PROFILES, Adapter, Onnx, fixed, load_bundle
from .world import Case, World, dev_case

HZ = 50
START, STOP, END = 50, 250, 350
SPEEDS = (0.0, 0.12, 0.16, 0.20)


def loads(w):
    values = np.zeros(2)
    force = np.zeros(6)
    for i, c in enumerate(w.d.contact):
        a, b = c.geom
        if w.floor not in (a, b):
            continue
        foot = a if b == w.floor else b
        if foot in w.feet:
            if abs(c.friction[0] - w.case.friction) > 1.0e-6:
                raise ValueError("foot friction mismatch")
            mj.mj_contactForce(w.m, w.d, i, force)
            values[w.feet.index(foot)] += force[0]
    return values


def episode(world, case, profile, policy, speed, trace=None):
    world.reset(case)
    a = Adapter(world.home, PROFILES[profile])
    data = []
    over = 0
    excess = np.zeros(14)
    status = "complete"
    history = []
    for tick in range(END):
        vx = speed if START <= tick < STOP else 0.0
        obs = a.observe(world.sense(), [vx, 0, 0])
        target = a.map(policy(obs))
        error = np.abs(target - np.clip(target, world.low, world.high))
        over += int(np.any(error > 0))
        excess = np.maximum(excess, error)
        try:
            world.advance(target)
        except FloatingPointError:
            status = "solver"
            break
        x, y, z, qw, qx, qy, qz = world.d.qpos[:7]
        tilt = np.degrees(np.arccos(np.clip(1 - 2 * (qx * qx + qy * qy), -1, 1)))
        yaw = np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        forces = loads(world)
        data.append([x, y, z, tilt, yaw, *forces])
        if trace:
            history.append((obs, a.raw, target, world.d.qpos.copy()))
        if tilt > 45 or z < 0.07:
            status = "fall"
            break
    states = np.array(data).reshape(-1, 7)
    if trace and history:
        obs, raw, target, qpos = map(np.array, zip(*history))
        np.savez_compressed(
            trace, obs=obs, raw=raw, target=target, qpos=qpos, states=states
        )
    result = score(states, status, over, speed)
    result["max_excess_rad"] = float(excess.max())
    result["over_joints"] = "|".join(
        world.m.actuator(int(i)).name for i in np.flatnonzero(excess)
    )
    return result


def score(s, status, over, speed):
    row = {
        "status": status,
        "ticks": len(s),
        "over_ticks": over,
        "peak_tilt_deg": None,
        "drift_mm": None,
        "dx_mm": None,
        "dy_mm": None,
        "yaw_deg": None,
        "onset_s": None,
        "stop_excursion_mm": None,
        "alternations": None,
    }
    if len(s):
        row.update(
            peak_tilt_deg=float(s[:, 3].max()),
            drift_mm=float(1000 * np.max(np.linalg.norm(s[:, :2], axis=1))),
        )
    if status != "complete":
        return row
    start, stop = s[START - 1], s[STOP - 1]
    during = s[START:STOP]
    after = s[STOP:]
    onset = np.flatnonzero(during[:, 0] - start[0] >= 0.03)
    # Count changes between single-support sides. Require two consecutive samples.
    last = prev = changes = 0
    for l, r in during[:, 5:7]:
        side = 1 if l > 1 and r < 0.2 else -1 if r > 1 and l < 0.2 else 0
        if side and side == prev and side != last:
            changes += int(last != 0)
            last = side
        prev = side
    row.update(
        dx_mm=float(1000 * (stop[0] - start[0])),
        dy_mm=float(1000 * (stop[1] - start[1])),
        yaw_deg=float(
            np.degrees(np.unwrap(s[:, 4])[STOP - 1] - np.unwrap(s[:, 4])[START - 1])
        ),
        onset_s=float((onset[0] + 1) / HZ) if len(onset) and speed else None,
        stop_excursion_mm=float(
            1000 * np.max(np.linalg.norm(after[:, :2] - stop[:2], axis=1))
        ),
        alternations=changes,
    )
    return row


def matrix(suite):
    if suite == "smoke":
        return [Case()], ["export"], [0.0, 0.2]
    if suite == "sweep":
        return [Case()], list(PROFILES), SPEEDS
    if suite == "dev":
        return [dev_case(i) for i in range(1910, 1926)], ["export"], SPEEDS
    raise ValueError(suite)


def provenance():
    try:

        def git(*args):
            return subprocess.check_output(
                ["git", *args], cwd=ROOT, text=True, stderr=subprocess.DEVNULL
            ).strip()

        return {
            "commit": git("rev-parse", "HEAD"),
            "dirty": bool(
                git("status", "--porcelain", "--", "lab", "uv.lock", "assets.lock.json")
            ),
        }
    except (OSError, subprocess.CalledProcessError):
        return {"commit": None, "dirty": None}


def run(suite, out, traces):
    world = World(load_bundle())
    controllers = {"onnx": Onnx(), "fixed": fixed}
    cases, profiles, speeds = matrix(suite)
    out.mkdir(exist_ok=False, parents=True)
    config = {
        "suite": suite,
        "git": provenance(),
        "python": platform.python_version(),
        "system": platform.system(),
        "mujoco": mj.__version__,
        "numpy": np.__version__,
        "onnxruntime": ort.__version__,
        "asset_lock_sha256": verify(),
        "uv_lock_sha256": digest(ROOT / "uv.lock"),
        "cases": list(map(asdict, cases)),
        "profiles": {p: asdict(PROFILES[p]) for p in profiles},
        "speeds": speeds,
        "ticks": [START, STOP, END],
        "policies": list(controllers),
    }
    (out / "config.json").write_text(
        json.dumps(config, indent=2) + "\n", encoding="utf8", newline="\n"
    )
    count = 0
    with (out / "episodes.csv").open("w", encoding="utf8", newline="") as f:
        for case in cases:
            for profile in profiles:
                for speed in speeds:
                    for name, policy in controllers.items():
                        path = (
                            out / f"{case.seed}-{profile}-{speed:.2f}-{name}.npz"
                            if traces
                            else None
                        )
                        row = {
                            "seed": case.seed,
                            "profile": profile,
                            "vx": speed,
                            "policy": name,
                        }
                        row.update(episode(world, case, profile, policy, speed, path))
                        if count == 0:
                            writer = csv.DictWriter(
                                f, fieldnames=row, lineterminator="\n"
                            )
                            writer.writeheader()
                        writer.writerow(row)
                        count += 1
    print(f"{count} episodes -> {out}")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("suite", choices=["smoke", "sweep", "dev"])
    cli.add_argument("out", type=Path, help="New directory, e.g. runs/dev-001")
    cli.add_argument("--traces", action="store_true")
    args = cli.parse_args()
    run(args.suite, args.out, args.traces)
