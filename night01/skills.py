"""Shared offline assay for episodic actions. No ONNX calls in the C controller."""

import ctypes as ct

import numpy as np

from . import direction, skill_models, unified
from .panel import hist
from .score import angles, sliding
from .simulator import HERE, Controller, callback
from .skill_models import DURATION


def source():
    return unified.source() + "\n" + (HERE / "skill.h").read_text()


def build():
    return direction.library(
        source()
        + """
API int action(const double*p,double*s,const double*o,double*u){
    int t=(int)s[100]++-50;
    return skill_tick(p,s,t,o,u);
}""",
        "skilltest",
    ).action


def base(name, n=6):
    p = np.zeros(64 + n * 14)
    p[:7] = DURATION[name], n, 0, 0.22, 0, 0.8 if name == "crouch" else 1.0, 18.0
    p[18] = 0.65
    p[32:59] = hist("hold01", 35)
    return p


def reference(name, fn):
    ref = callback(skill_models.model(name))
    code = ct.cast(fn, Controller)

    @Controller
    def do(p, s, o, u):
        state = ct.cast(s, ct.POINTER(ct.c_double))
        t = int(state[100]) - 50
        if 0 <= t < DURATION[name]:
            state[100] += 1.0
            return ref(p, s, o, u)
        return code(p, s, o, u)

    return do


def streak(x):
    bounds = np.diff(np.r_[False, x, False].astype(int))
    start = np.where(bounds == 1)[0]
    end = np.where(bounds == -1)[0]
    return int((end - start).max(initial=0))


def metrics(sim, name, y, h):
    tr = sim.trace[: len(y)]
    n = DURATION[name]
    tilt, yaw = angles(y)
    j = min(50 + n, len(y))
    bad = int(np.bitwise_or.reduce(y[:, 15].astype(int)))
    if len(y) < 50 or len(y) < n + 150:
        return {
            "success": False,
            "hard": ["truncated"],
            "errors": [],
            "ticks": len(y),
            "mask": bad,
        }
    reasons = []
    hard = []
    if bad & 1:
        hard.append("limit")
    if bad & 30:
        hard.append("solver")
    if name != "roulade" and tilt.max() > (95 if name == "ground_pick" else 45):
        hard.append("fall")
    if name not in ["ground_pick", "sitstand", "roulade"] and tr[:, 14].max() > 0.2:
        hard.append("support")
    drift = float(np.linalg.norm(y[-25:, :2] - y[-26, :2], axis=1).max())
    if (
        tilt[-25:].max() >= 8
        or not (y[-25:, 7:9] >= 0.2).all()
        or tr[-25:, 14].max() >= 0.2
        or drift > 0.015
    ):
        reasons.append("balance")
    z0 = float(y[35:50, 2].mean())
    depth = z0 - y[:, 2]
    pitch = np.degrees(np.unwrap(np.arctan2(-tr[:, 23], tr[:, 24])))
    e = {}
    if name in ("sitstand", "crouch"):
        e["depth"] = float(depth[50:j].max())
        e["sustained"] = streak(depth[50:j] >= 0.025)
        if name == "sitstand":
            e["seat"] = float(depth[125:150].min())
            e["seat_tilt"] = float(tilt[125:150].max())
            if e["seat"] < 0.035 or e["seat_tilt"] >= 35:
                reasons.append("seat")
        elif e["sustained"] < 25:
            reasons.append("shallow")
        if abs(y[-20:, 2].mean() - z0) > 0.012:
            reasons.append("height")
    elif name == "idle_chest":
        a = pitch[50:j] - np.mean(pitch[50:j])
        e["range"] = float(np.ptp(a))
        e["cycles"] = int(((a[:-1] <= 0) & (a[1:] > 0)).sum())
        if e["range"] < 6 or e["cycles"] < 2 or np.any(y[50:j, 7:9] < 0.2):
            reasons.append("chest")
    elif name == "ground_pick":
        dx = tr[:, 6] - y[:, 0]
        d = np.hypot(np.maximum(tr[:, 8] - 0.045, 0), np.maximum(0.055 - dx, 0))
        k = int(np.argmin(d[50:j])) + 50
        e.update(
            beak_z=float(tr[k, 8]), forward=float(dx[k]), miss=float(d[k]), grasp=None
        )
        if d[k] > 0:
            reasons.append("reach")
    elif name.startswith("kick"):
        side = int(name == "kick_right")
        contact = tr[:, 9 + side] > 0.002
        v = np.linalg.norm(tr[:, 3:5], axis=1)
        k = int(np.argmax(v))
        a = float(np.degrees(np.arctan2(tr[k, 4], tr[k, 3])))
        e.update(
            hit=bool(contact.any()),
            speed=float(v[k]),
            direction=a,
            travel=float(tr[-1, 0] - tr[0, 0]),
            other=float(tr[:, 10 - side].max()),
            ball0=tr[0, :2].tolist(),
            contact_tick=int(np.argmax(contact)) if contact.any() else None,
        )
        if not e["hit"] or e["contact_tick"] < 50 or e["contact_tick"] > k:
            reasons.append("contact")
        if e["speed"] < 0.30 or e["travel"] < 0.12:
            reasons.append("weak")
        if abs(a) > 30:
            reasons.append("direction")
    elif name == "hop_stable":
        free = (tr[:, 15] == 0) & (np.arange(len(y)) >= 50)
        feet = tr[:, 17:19].min(1)
        e.update(
            air=streak(free),
            clearance=float(feet[free].max(initial=0)),
            rise=float(y[50:, 2].max() - z0),
        )
        if e["air"] < 2 or e["clearance"] < 0.005 or e["rise"] < 0.01:
            reasons.append("flight")
    elif name == "roulade":
        e.update(
            roll=float(pitch[-1] - pitch[49]),
            inverted=bool(tilt.max() > 150),
            gyro=float(np.degrees(tr[50:, 26].sum() * 0.02)),
        )
        if e["roll"] < 330 or not e["inverted"] or e["gyro"] < 290:
            reasons.append("roll")
    return {
        "success": not (hard or reasons),
        "hard": hard,
        "errors": reasons,
        "ticks": len(y),
        "tilt": float(tilt.max()),
        "end_tilt": float(tilt[-25:].max()),
        "drift": drift,
        "slip": float(sliding(y)),
        "yaw": float(np.degrees(yaw[-1] - yaw[49])),
        "body_force": float(tr[:, 14].max()),
        "foot_force": float(tr[:, 12:14].max()),
        "joint_speed": float(tr[:, 16].max()),
        "rms": float(np.sqrt(h[:, 18:].mean(0)).max()),
        "jump": float(abs(np.diff(y[:, 64:78], axis=0)).max()),
        "excess": float(abs(y[:, 64:78] - y[:, 78:92]).max()),
        "over": int(np.count_nonzero(y[:, 15].astype(int) & 1)),
        "effect": e,
    }


def evaluate(sim, fn, p, name, i, world="nominal", profile="export"):
    x, h = sim.prepare(i, name, world, profile)
    y = sim.run(fn, x, p)
    return y, metrics(sim, name, y, h)
