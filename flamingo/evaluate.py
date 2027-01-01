"""Replay archived Flamingo controllers using the shared offline simulation."""
import argparse
import ctypes as ct
import hashlib
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from experiment01.score import angles, sliding
from sim.frozen_env import inputs
from sim.native import ENGINE, PKG, Runtime, checked, compile_text

HERE = Path(__file__).resolve().parent
SOURCES = {"v1": "cycle.c", "v2": "flamingo_02.c", "v3": "flamingo_03.c"}
TICKS = 420
HZ = 200


def archive(version):
    return json.loads((HERE / version / "metrics.json").read_bytes())


def policy(version):
    """Compile the extension together with its pinned C helpers, never into the original package."""
    name = SOURCES[version]
    hashes = archive("v2" if version == "v1" else version)["hashes"]
    src = checked(HERE / version / name, hashes[name])
    base = checked(PKG / "controller.c", hashes["controller.c"])
    checked(PKG / "constants.bin", hashes["constants.bin"])
    checked(ENGINE, hashes["engine.c"])
    library = compile_text("flamingo_" + version, (base + b"\n" + src).decode("utf8"))
    lib = ct.CDLL(str(library))
    if version == "v1":
        config = json.loads((HERE / version / "parameters.json").read_bytes())
        # Restore the original 520x16 table, including its sentinels.
        frames = np.array(config["keyframes"], dtype="<f8")
        keys = np.zeros((520, 16), dtype="<f8")
        keys[:, 0] = np.arange(520) + 10000
        keys[:len(frames), :15] = frames
        gains = np.array(config["gains"], dtype="<f8")
        for label, array in (("keys", keys), ("gains", gains)):
            if hashlib.sha256(array).hexdigest() != config[label + "_sha256"]:
                raise ValueError(f"Invalid V1 {label}")
        lib.setpath.argtypes = (ct.c_void_p, ct.c_void_p)
        lib.setpath.restype = None
        lib.setpath(keys.ctypes.data, gains.ctypes.data)
    return lib.flamingo


def replay(runtime, action, seed):
    """Sample contacts and clearance after each physics step, outside the policy."""
    sim = runtime.sim
    sim.reset(seed, seed % 4)
    commands = inputs(seed, TICKS, 0, bool(seed))[0]
    m, d = sim.m, sim.d
    right = sim.w.feet[1]
    mesh = m.mesh(m.geom_dataid[right])
    start = int(mesh.vertadr[0])
    vertices = m.mesh_vert[start:start + int(mesh.vertnum[0])]
    poses = [d.qpos.copy()]
    samples = []
    step = sim.v.mj_step
    step.argtypes = (ct.c_void_p, ct.c_void_p)
    step.restype = None
    errors = []

    @ct.CFUNCTYPE(None, ct.c_void_p, ct.c_void_p)
    def observe(pm, pd):
        step(pm, pd)
        if errors:
            return
        try:
            poses.append(d.qpos.copy())
            force = np.zeros(6)
            left_load = 0.
            right_contact = other = False
            for i in range(d.ncon):
                pair = d.contact[i]
                if sim.w.floor not in pair.geom or pair.efc_address < 0:
                    continue
                geom = pair.geom1 + pair.geom2 - sim.w.floor
                if geom == sim.w.feet[0]:
                    mj.mj_contactForce(m, d, i, force)
                    left_load += force[0]
                elif geom == right:
                    right_contact = True
                else:
                    other = True
            z = d.geom_xpos[right, 2] + (vertices @ d.geom_xmat[right, 6:9]).min()
            samples.append((left_load, right_contact, other, 1000 * z))
        except Exception as exc:
            errors.append(exc)  # Do not unwind a Python exception through C.

    sim.v.mj_step = observe
    try:
        y = sim.run(action, commands, runtime.params)
    finally:
        sim.v.mj_step = step
    if errors:
        raise errors[0]
    q = np.array(poses)
    # A refused command records a terminal status row without a physics step.
    n = len(y) - int(bool(int(y[-1, 15]) & 16))
    if len(samples) != 4 * n or not np.array_equal(q[4::4, :7], y[:n, :7]):
        raise RuntimeError("Control and physical trajectories disagree")
    return q, y, np.array(samples, dtype=float).reshape(-1, 4)


def longest(mask):
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False])).reshape(-1, 2)
    return max(edges, key=lambda pair: pair[1] - pair[0], default=(0, 0))


def support(samples):
    left, right, other, _ = samples.T
    return (left > .2) & (right == 0) & (other == 0)


def score(model, q, y, samples):
    """Evaluate both objectives on the longest continuous single-support interval."""
    start, stop = longest(support(samples))
    height = samples[start:stop, 3]
    peak = float(height.max(initial=0))
    tilt, yaw = angles(y)
    flags = int(np.bitwise_or.reduce(y[:, 15].astype(int)))
    stable = bool(len(y) == TICKS and not flags and not samples[:, 2].any()
                  and (y[-25:, 7:9] > .2).all() and tilt[-25:].max() < 8)

    def seconds(lo, hi):
        a, b = longest((height >= lo) & (height <= hi))
        return float((b - a) / HZ)

    target = seconds(25, 35)
    relaxed = seconds(22.5, 37.5)
    duration = len(height) / HZ
    result = dict(frames=len(y), flags=flags, stable_end=stable, one_foot_s=duration,
                  short=stable and duration >= .2 and peak >= 22.5, peak_mm=peak,
                  target_s=target, relaxed_s=relaxed, pass_support2s=stable and duration >= 2,
                  pass_30mm_2s=stable and target >= 2, pass_30mm_relaxed=stable and relaxed >= 2,
                  peak_tilt=float(tilt.max()), final_tilt=float(tilt[-1]),
                  sim_sha256=hashlib.sha256(y).hexdigest())
    if len(y) > 49:
        result.update(yaw_drift_deg=float(np.degrees(yaw[-1] - yaw[49])),
                      slide_mm=float(sliding(y) * 1000))
    if len(q) > 1:
        hip = q[1:, 7:11:2]
        bounds = model.jnt_range[1:5:2]
        margin = np.degrees(np.minimum(hip - bounds[:, 0], bounds[:, 1] - hip))
        result.update(left_hip_margin_deg=margin.min(axis=0).tolist(),
                      left_hip_1deg_s=((margin < 1).sum(axis=0) / HZ).tolist())
    if duration >= 2:
        mid = (start + stop) // 2
        result["mid_height_mm"] = float(np.median(samples[mid-HZ:mid+HZ, 3]))
    return result


def pairs(suite):
    if suite == "nominal":
        yield 0, {**archive("v2")["nominal"][0], **archive("v3")["nominal"][0]}
        return
    version, group = suite.split("-")
    for row in archive(version)[group]:
        yield row["seed"], row


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--suite", choices=("nominal", "v2-previous", "v2-heldout",
                                         "v3-previous", "v3-heldout"), default="nominal")
    cli.add_argument("--check", action="store_true", help="Require exact archived trajectory and scores")
    args = cli.parse_args()
    rt = Runtime()
    actions = {}
    for seed, row in pairs(args.suite):
        for version in SOURCES:
            if version not in row:
                continue
            if version not in actions:
                actions[version] = policy(version)
            recordings = replay(rt, actions[version], seed)
            result = score(rt.sim.m, *recordings)
            result["inside_rad"] = float(rt.sim.state[799])
            expected = row[version]
            if args.check:
                for key in result.keys() & expected.keys():
                    if result[key] != expected[key]:
                        raise ValueError(f"{version} {seed} differs from archive at {key}")
            print(json.dumps(dict(seed=seed, version=version, **result), allow_nan=False))


if __name__ == "__main__":
    main()
