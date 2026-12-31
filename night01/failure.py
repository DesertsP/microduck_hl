"""Development failure reproduction, isolated interventions and local robustness.
Repeated perturbations of the same machine are not independent animals.
"""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import ctypes as ct
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .hybrid import build
from .options import library
from .pace import make
from .program import compile_program
from .score import angles, assess, support, switches
from .simulator import Case, Sim, inputs, rotation

CAUSES = {
    124021: ("baseline", 0.16),
    124125: ("1-0.001-1", 0.16),
    124094: ("2-0.001-2", 0.16),
    124020: ("2-0.001-1", 0.16),
    124025: ("2-0.001-3", 0.2),
    124062: ("0-0.01-3", 0.2),
    124064: ("1-0.001-3", 0.2),
    124103: ("1-0.001-1", 0.16),
}
PERM = np.r_[9:14, 5:9, 0:5]
SIGN = np.array([-1] * 5 + [1, 1, -1, -1] + [-1] * 5)
BODY = np.r_[0:2, 11:16, 7:11, 2:7]
REFLECT = np.diag([1.0, -1.0, 1.0])


def init():
    global s, nav, params, frame, new, alternatives
    s = Sim()
    s.reset()
    frame = s.d.xmat.reshape(-1, 3, 3).copy()
    nav = build("nav.c")
    params = library("position")[1]
    new = ct.CDLL(str(compile_program())).control
    alternatives = {
        "stand": make(standing=("stand01", 96), braking=None),
        "hold": make(braking=None),
        "brake": make(),
        "fast": make(),
        "other": make("sen6"),
    }
    alternatives["fast"][7] = 0.075


def mirror(s, what):
    c, m, b = s.c, s.m, s.base
    if what in ("mirror", "flipBias"):
        c.bias[:] = np.array(c.bias)[PERM] * SIGN
    if what in ("mirror", "flipFloor"):
        c.ground[:] = np.array(c.ground).reshape(-1, 2)[:, ::-1].ravel()
        feet = s.w.feet
        m.geom_pos[feet, 2] = m.geom_pos[feet[::-1], 2]
    if what != "mirror":
        return
    c.rotation[:] = (REFLECT @ np.array(c.rotation).reshape(3, 3) @ REFLECT).ravel()
    c.fr[:] = np.array(c.fr)[PERM]
    m.dof_armature[6::2] = m.dof_armature[6::2][PERM]
    m.jnt_range[2::2] = m.jnt_range[2::2][PERM]
    ratio = m.body_mass[1:] / b["body_mass"][1:]
    m.body_mass[1:] = b["body_mass"][1:] * ratio[BODY[1:] - 1]
    m.body_inertia[1:] = b["body_inertia"][1:] * ratio[BODY[1:] - 1, None]
    for i in range(1, m.nbody):
        j = BODY[i]
        if i == 10:
            shift = m.body_ipos[j] - b["body_ipos"][j]
            m.body_ipos[i] = b["body_ipos"][i] + frame[i].T @ REFLECT @ frame[j] @ shift
    # Mirror deviations around native geometry, preserving nominal asymmetric parts.
    length = m.body_pos - b["body_pos"]
    m.body_pos[6, 1] = b["body_pos"][6, 1] - length[15, 0]
    m.body_pos[15, 0] = b["body_pos"][15, 0] - length[6, 1]
    orig = m.jnt_axis[1::2].copy()
    for i, j in enumerate(PERM):
        a, bod = m.jnt_bodyid[1 + i * 2], m.jnt_bodyid[1 + j * 2]
        delta = orig[j] - [0.0, 0.0, 1.0]
        axis = np.array([0.0, 0.0, 1.0]) - SIGN[i] * (
            frame[a].T @ REFLECT @ frame[bod] @ delta
        )
        m.jnt_axis[1 + 2 * i : 3 + 2 * i] = axis / np.linalg.norm(axis)


def adjust(s, seed, what, x):
    level = float(what[5:]) if what.startswith("level") else 1.0
    c = s.reset(seed, seed % 4, level=level)
    b, m = s.base, s.m
    if what == "floor":
        c.ground[:] = np.ones(6)
    if what == "pad":
        m.geom_pos[:] = b["geom_pos"]
    if what == "compliance":
        c.compliance[:] = [0.02] * 3
    if what == "power":
        c.voltage, c.drop = 7.7, 0.1
    if what == "lag":
        c.lag = 4
    if what == "imu":
        c.imu_lag = 1 - c.imu_lag
    if what == "mount":
        c.rotation[:] = np.eye(3).ravel()
    if what == "bias":
        c.bias[:] = np.zeros(14)
    if what == "length":
        m.body_pos[:] = b["body_pos"]
    if what == "axes":
        m.jnt_axis[:] = b["jnt_axis"]
    if what == "inertia":
        m.dof_armature[:] = b["dof_armature"]
    if what == "gap":
        m.jnt_range[:] = b["jnt_range"]
    if what == "friction":
        c.fr[:] = np.ones(14)
    if what == "mass":
        for k in ("body_ipos", "body_mass", "body_inertia"):
            getattr(m, k)[:] = b[k]
    if what == "noise":
        x[:, 10:] = 0.0
    if what.startswith("near"):
        k = int(what[4:])
        rng = np.random.default_rng([seed, k, 19100])
        c.bias[:] = np.array(c.bias) + rng.uniform(-0.002, 0.002, 14)
        c.rotation[:] = (
            rotation(rng.uniform(-0.003, 0.003, 3)) @ np.array(c.rotation).reshape(3, 3)
        ).ravel()
        c.voltage += rng.uniform(-0.04, 0.04)
        c.fr[:] = np.array(c.fr) * rng.uniform(0.98, 1.02, 14)
        c.ground[:] = np.array(c.ground) * rng.uniform(0.97, 1.03, 6)
        x[:, 10:] = inputs(220000 + k, "long")[0][: len(x), 10:]
    if what.startswith("sense"):
        k = int(what[5:])
        x[:, 10:] = inputs(225000 + k, "long")[0][: len(x), 10:]
    mirror(s, what)
    s.w.reset(Case())
    s.d = s.w.d


def run_case(arg):
    seed, policy, variant = arg
    key, vx = CAUSES[seed]
    x, _ = inputs(seed, "long", vx)
    adjust(s, seed, variant, x)
    if policy == "original":
        ctrl, p = nav, params[key]
    elif policy == "onnx":
        ctrl, p = "onnx", None
    else:
        ctrl, p = new, alternatives[policy]
    y = s.run(ctrl, x, p, stopx=10.0)
    info = assess(y, "long")
    tilt, _ = angles(y)
    j = int(y[-1, 95])
    first = np.flatnonzero(tilt > 10)
    phase = (
        "stand"
        if len(y) <= 50
        else "brake"
        if j >= 0
        else "start"
        if len(y) < 150
        else "walk"
    )
    # Actual body orientation, contact sequence and command discontinuities.
    change = np.abs(np.diff(np.vstack((s.w.home, y[:, 64:78])), axis=0))
    delta = change.max(1)
    progress = np.flatnonzero(y[50:, 0] - y[min(len(y) - 1, 49), 0] >= 0.03)
    info.update(
        seed=seed,
        task="long",
        vx=vx,
        policy=policy,
        case=variant,
        phase=phase,
        stop_at=j,
        t10=int(first[0]) if len(first) else None,
        first30=int(progress[0]) + 50 if len(progress) else None,
        start_changes=switches(support(y[:150])),
        max_delta=float(delta.max()),
        delta_tick=int(delta.argmax()),
        delta_joint=int(change[delta.argmax()].argmax()),
        p99_delta=float(np.percentile(delta, 99)),
        stop_delta=float(delta[j:].max()) if j >= 0 else None,
        angle_start=float(tilt[min(49, len(y) - 1)]),
        angle_stop=float(tilt[j - 1]) if j >= 0 else None,
    )
    if variant == "exact" and policy == "original":
        info["trace"] = y
    return info


def run(out, jobs):
    base = Path("runs") / out
    base.mkdir(exist_ok=False)
    controls = ["original", "onnx", "stand", "hold", "brake", "fast", "other"]
    variants = [
        "exact",
        "mirror",
        "flipFloor",
        "flipBias",
        "floor",
        "pad",
        "compliance",
        "power",
        "lag",
        "imu",
        "mount",
        "bias",
        "length",
        "axes",
        "gap",
        "friction",
        "mass",
        "inertia",
        "noise",
        "level0.75",
        "level0.9",
        "level1.1",
    ]
    neighbors = [f"near{i}" for i in range(24)] + [f"sense{i}" for i in range(8)]
    tasks = [(i, c, "exact") for i in CAUSES for c in controls]
    tasks += [
        (i, c, k)
        for k in variants[1:] + neighbors
        for i in (124021, 124125, 124094)
        for c in ("original", "hold", "brake", "fast", "other")
    ]
    tasks += [
        (i, c, k)
        for k in ["mirror", *neighbors[:8]]
        for i in list(CAUSES)[3:]
        for c in ("original", "brake", "fast")
    ]
    start = time.monotonic()
    with (
        ProcessPoolExecutor(jobs, initializer=init) as pool,
        (base / "stats.jsonl").open("x") as f,
    ):
        for j, r in enumerate(pool.map(run_case, tasks)):
            if "trace" in r:
                np.save(base / f"{r['seed']}.npy", r.pop("trace"))
            f.write(json.dumps(r) + "\n")
            if (j + 1) % 64 == 0:
                f.flush()
                print(j + 1, len(tasks), round(time.monotonic() - start, 1), flush=True)


if __name__ == "__main__":
    run(sys.argv[1], int(sys.argv[2]))
