"""Continuous development route. No reset of the robot, bus, filter or raw action.
All clearance/arm inputs are explicit fixtures. Stop issuing new targets upon failure."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import ctypes as ct
import json
import sys
import time
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from . import frozen, score, skill_models
from .arena import Arena
from .simulator import Controller, callback, deadline

# t=0..299: rest, walk 3 s, settle 2 s. Two single-use action windows.
# Each code slot includes the same 50 preparation and 100 settling ticks as tested alone.
N = 1175


def init(package):
    global data, lib, sim, ref
    lib, data = frozen.open_package(Path(package))
    lib.duck_step.argtypes = [ct.c_void_p] * 4 + [ct.c_int]
    lib.duck_action.argtypes = [ct.c_void_p] * 4 + [ct.c_int] * 2
    lib.duck_reset.argtypes = [ct.c_void_p]
    lib.duck_reset.restype = None
    lib.duck_finished.argtypes = [ct.c_void_p]
    skill_models.DURATION["sequence"] = N - 150
    sim = Arena()
    ref = {
        k: callback(skill_models.model(k))
        for k in ("walk", "sitstand", "kick_left", "kick_right")
    }


def sequence(i, world, side, style, ball):
    x, _ = sim.prepare(i, "sequence", world)
    x[50:200, 0] = 0.16
    x[350:450, 0] = 1.0
    x[875:1075, 0] = 0.16
    if ball:
        import mujoco as mj

        dx, dy = np.random.default_rng([i, 3218]).uniform(-0.01, 0.01, 2)
        sim.d.qpos[35:38] = [
            0.36 + dx,
            (0.043 + dy) * (1 if side == "kick_left" else -1),
            0.035,
        ]
        mj.mj_forward(sim.m, sim.d)
    t = 0
    veto = None
    prev_slot = 0
    passed = []
    trims = 0.0
    ctx = sim.c
    code_walk = style in ("code", "cross")
    code_skill = style in ("code", "mix")

    def reject(j, why):
        nonlocal veto
        veto = [j, why]

    @Controller
    def step(p, state, obs, u):
        nonlocal t, prev_slot, trims
        j = t
        t += 1
        if veto:
            return 1
        slot = (
            1
            if 300 <= j < 650
            else (5 if side == "kick_left" else 6)
            if 650 <= j < 825
            else 0
        )
        if not code_skill:
            slot = slot if 350 <= j < 500 or 700 <= j < 725 else 0
        a = ct.cast(state, ct.POINTER(ct.c_double))
        opt = code_skill if slot else code_walk
        if prev_slot != slot:
            if code_skill and prev_slot and not lib.duck_finished(state):
                reject(j, "unfinished")
                return 1
            if code_skill or code_walk:
                # A latch may not be bypassed by a reset. Require stationary, near upright
                # measurements before an explicit boundary authorization.
                if (
                    a[0] != 0
                    or obs[5] > -0.97
                    or sum(obs[k] ** 2 for k in range(3)) > 0.49
                ):
                    reject(j, "unsafe_switch")
                    return 1
                trims += sum(a[800 + k] for k in range(14))
                lib.duck_reset(state)
            passed.append(j)
            prev_slot = slot
        if opt:
            ctx.head = ctx.legs = ctx.scale = 1.0
            status = (
                lib.duck_action(p, state, obs, u, 223, slot)
                if slot
                else lib.duck_step(p, state, obs, u, 31)
            )
            if status:
                reject(j, "inhibit_" + str(int(a[9])))
                return 1
            return 0
        if slot > 1:
            ctx.head = ctx.legs = 1.0
        else:
            ctx.head, ctx.legs = 0.5, 0.7
        ctx.scale = 7.4 / min(9.5, max(6.0, ctx.voltage)) if style == "adapt" else 1.0
        return ref["walk" if slot == 0 else "sitstand" if slot == 1 else side](
            p, state, obs, u
        )

    y = sim.run(step, x, data)
    if veto:
        y = y[:-1]
    assert len(y) > 0
    m = len(y)
    tr = sim.trace[:m]
    tilt, yaw = score.angles(y)
    mask = int(np.bitwise_or.reduce(y[:, 15].astype(int)))
    hard = []
    errors = []
    if veto:
        hard.append(veto[1])
    if mask & 1:
        hard.append("limit")
    if mask & 30:
        hard.append("solver")
    fall = np.flatnonzero(tilt > 45.0)
    if len(fall):
        hard.append("fall")
    if m < N:
        errors.append("truncated")
    phases = [
        (0, 50, "home"),
        (50, 200, "walk"),
        (200, 300, "stop"),
        (300, 350, "prepare"),
        (350, 450, "seat"),
        (450, 650, "up"),
        (650, 700, "transfer"),
        (700, 725, "kick"),
        (725, 875, "rest"),
        (875, 1075, "resume"),
        (1075, N, "finish"),
    ]
    z = {}
    for l, b, k in phases:
        if l >= m:
            break
        z[k] = dict(
            peak=float(tilt[l:b].max()),
            end=float(tilt[min(b, m) - 1]),
            force=float(tr[l:b, 12:15].max()),
            over=int(np.count_nonzero(y[l:b, 15].astype(int) & 1)),
        )
        if l:
            z[k].update(
                omega=y[l, 16:19].tolist(),
                prior=y[l - 1, 50:64].tolist(),
                jump=float(abs(y[l, 64:78] - y[l - 1, 64:78]).max()),
            )
    if m >= 450:
        loaded = int((tr[425:450, 14] > 0.2).sum())
        drop = float(y[315:345, 2].mean() - y[425:450, 2].max())
        z["seat"].update(loaded=loaded, depth=drop)
        if loaded < 20 or drop < 0.035:
            errors.append("seat")
    for j in (300, 650, 825, N):
        if m < j:
            continue
        if (
            tilt[j - 25 : j].max() >= 8
            or y[j - 25 : j, 7:9].min() < 0.2
            or tr[j - 25 : j, 14].max() > 0.2
            or np.linalg.norm(y[j - 25 : j, :2] - y[j - 26, :2], axis=1).max() > 0.01
        ):
            errors.append("balance_" + str(j))
    for l, b, k in ((50, 200, "walk"), (875, 1075, "resume")):
        if m < b + 100:
            continue
        delta = (y[l:b, :2] - y[l - 1, :2]) @ np.array(
            [np.cos(yaw[l - 1]), np.sin(yaw[l - 1])]
        )
        halt = float(np.linalg.norm(y[b : b + 100, :2] - y[b - 1, :2], axis=1).max())
        count = score.switches(score.support(y[l:b]))
        z[k].update(dx=float(delta[-1]), stop=halt, steps=count)
        if (
            delta[-1] < 0.16 * (b - l) * 0.02 * 0.4
            or count < 4
            or delta[:75].max() < 0.03
        ):
            errors.append(k)
        if halt > 0.05:
            errors.append("brake_" + k)
    hit = False
    if m > 700:
        speed = np.linalg.norm(tr[:, 3:5], axis=1)
        j = int(speed.argmax())
        direction = float(np.degrees(np.arctan2(tr[j, 4], tr[j, 3])))
        contact = np.flatnonzero(tr[:, 9 + int(side == "kick_right")] > 0.002)
        hit = bool(
            len(contact)
            and 700 <= contact[0] <= j
            and speed[j] >= 0.3
            and abs(direction) <= 30
            and tr[-1, 0] - tr[0, 0] >= 0.12
        )
        z["kick"].update(
            speed=float(speed[j]),
            direction=direction,
            first=int(contact[0]) if len(contact) else None,
            ball_offset=(tr[699, :2] - y[699, :2]).tolist(),
        )
    return dict(
        seed=i,
        world=world,
        side=side,
        policy=style,
        ball=ball,
        veto=veto,
        switches=passed,
        hard=hard,
        errors=errors,
        success=not (hard or errors),
        effect=hit,
        phase=z,
        ticks=m,
        trim=trims + sum(sim.state[800:814]),
        fall=int(fall[0]) if len(fall) else None,
        peak=float(tilt.max()),
        over=int(np.count_nonzero(y[:, 15].astype(int) & 1)),
        jump=float(np.abs(np.diff(y[:, 64:78], axis=0)).max(initial=0)),
    )


def one(arg):
    i, w, styles = arg
    return [
        sequence(
            i,
            w,
            "kick_left" if (i + i // 4) % 2 else "kick_right",
            style,
            bool((i // 4) % 2),
        )
        for style in styles
    ]


def run(key, path, first, n, jobs, line):
    folder = Path("runs") / key
    folder.mkdir(exist_ok=False)
    tasks = [
        (i, w, line.split(","))
        for i in range(first, first + n)
        for w in [
            "nominal",
            [
                "lowSagFloor",
                "mixedFault",
                "ankleMount+1",
                "ankleMount-1",
                "joint_mix",
                "warm10",
                "RLegWeak",
            ][i % 7],
        ]
    ]
    t = time.monotonic()
    z = defaultdict(Counter)
    with (
        ProcessPoolExecutor(jobs, initializer=init, initargs=(path,)) as pool,
        (folder / "stats.jsonl").open("x") as f,
    ):
        for j, b in enumerate(pool.map(one, tasks)):
            for r in b:
                f.write(json.dumps(r) + "\n")
                k = z[r["world"] + "/" + r["policy"]]
                k["n"] += 1
                k["hard"] += int(bool(r["hard"]))
                k["pass"] += int(r["success"])
                k["ball"] += int(r["ball"])
                k["hit"] += int(r["effect"])
                k.update(r["hard"] + r["errors"])
            if j % 32 == 0:
                deadline()
                f.flush()
                print(j, len(tasks), round(time.monotonic() - t, 1), flush=True)
    (folder / "summary.json").write_text(json.dumps(z, indent=1))


if __name__ == "__main__":
    run(*sys.argv[1:3], *map(int, sys.argv[3:6]), sys.argv[6])
