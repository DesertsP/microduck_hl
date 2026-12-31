"""Deterministic paired worlds. The C loop uses the exact local MuJoCo DLL."""

import ctypes as ct
import json
import time
from pathlib import Path

import mujoco as mj
import numpy as np

from lab.policy import PROFILES, Onnx, load_bundle
from lab.world import Case, World

from .build import compile_c

HERE = Path(__file__).resolve().parent
END = json.loads((HERE / "clock.json").read_bytes())["end_epoch"]
D = ct.c_double
P = ct.c_void_p
Controller = ct.CFUNCTYPE(ct.c_int, P, P, ct.POINTER(D), ct.POINTER(D))
FIELDS = {
    "home": 14,
    "low": 14,
    "high": 14,
    "kp": 1,
    "voltage": 1,
    "drop": 1,
    "lag": 1,
    "imu_lag": 1,
    "vel_lag": 1,
    "scale": 1,
    "head": 1,
    "legs": 1,
    "ticks": 1,
    "feet": 2,
    "rotation": 9,
    "bias": 14,
    "fr": 14,
    "ground": 6,
    "compliance": 3,
    "p": 13,
    "stopx": 1,
    "stopframes": 1,
}
KEYS = [
    "error_gain_ratio",
    "load_friction_external_quad",
    "load_friction_motor_quad",
    "dtheta_stribeck",
    "alpha",
    "friction_base",
    "load_friction_external",
    "load_friction_motor",
    "friction_stribeck",
    "load_friction_external_stribeck",
    "load_friction_motor_stribeck",
    "kt",
    "R",
]


class Config(ct.Structure):
    _fields_ = [(k, D * n if n != 1 else D) for k, n in FIELDS.items()]


def deadline():
    if time.time() >= END - 2:
        raise TimeoutError("12 h budget expired")


def callback(fn):
    @Controller
    def wrap(p, s, obs, a):
        try:
            x = fn(np.ctypeslib.as_array(obs, shape=(61,)).astype("f"))
            np.ctypeslib.as_array(a, shape=(14,))[:] = x
            return 0
        except Exception:  # noqa: BLE001 - do not unwind across the C ABI
            return 1

    return wrap


def inputs(seed, task="short", vx=0.2, noise=True):
    r = np.random.default_rng([seed, 731])
    stops = []
    if task == "short":
        n = 350
    elif task == "stand":
        n = 30000
    elif task == "long":
        n = 6150
    elif task == "cycle":
        n = 50
        for _ in range(50):
            duration = int(r.integers(100, 301))
            pause = int(r.integers(100, 201))
            stops.append((n, n + duration, n + duration + pause, r.choice([0.16, 0.2])))
            n += duration + pause
    else:
        n = int(task)
    x = np.zeros((n, 44))
    if task == "stand":
        angles = np.concatenate([r.permutation(8) for _ in range(8)])[:60] * np.pi / 4
        for i, a in enumerate(angles):
            x[250 + 500 * i : 255 + 500 * i, 7:9] = 0.9 * np.array(
                [np.cos(a), np.sin(a)]
            )
    elif task == "cycle":
        for i, j, _, speed in stops:
            x[i:j, 0] = speed
    elif task == "short":
        x[50:250, 0] = vx
    elif task == "long":
        x[50:, 0] = vx
    else:
        x[50 : n - 100, 0] = vx
    if noise:
        x[:, 10:] = r.uniform(-1, 1, (n, 34)) * np.repeat(
            [0.03, 0.01, 0.001, 0.25], [3, 3, 14, 14]
        )
    return x, stops


def rotation(angles):
    _x, _y, _z = angles
    X, Y, Z = np.sin(angles)
    a, b, c = np.cos(angles)
    return np.array(
        [
            [b * c, c * Y * X - Z * a, c * Y * a + Z * X],
            [b * Z, Z * Y * X + c * a, Z * Y * a - c * X],
            [-Y, b * X, b * a],
        ]
    )


class Sim:
    def __init__(self, engine=None):
        self.w = w = World(load_bundle())
        self.m = m = w.m
        self.v = ct.CDLL(str(Path(mj.__file__).parent / "mujoco.dll"))
        self.lib = ct.CDLL(str(engine or compile_c(HERE / "engine.c", True)))
        self.lib.inspect.argtypes = [P, P, P, ct.c_int]
        self.lib.rollout.argtypes = [P] * 10 + [ct.c_int, ct.c_int]
        self.net = None
        self.base = {
            k: getattr(m, k).copy()
            for k in (
                "body_mass",
                "body_inertia",
                "body_ipos",
                "body_pos",
                "jnt_axis",
                "jnt_range",
                "geom_pos",
                "geom_solref",
                "dof_armature",
            )
        }
        self.checked = False

    def reset(self, seed=0, fam=0, profile="export", level=1.0, alt=False):
        w, m = self.w, self.m
        for k, v in self.base.items():
            getattr(m, k)[:] = v
        c = self.c = Config()
        c.home[:] = w.home
        c.low[:] = np.maximum(w.low, m.jnt_range[1::2, 0])
        c.high[:] = np.minimum(w.high, m.jnt_range[1::2, 1])
        c.feet[:] = w.feet
        c.p[:] = [w.p[k] for k in KEYS]
        c.kp = w.kp
        prof = PROFILES[profile]
        c.scale, c.legs, c.head = prof.scale, prof.legs, prof.head
        c.ticks = 5 if alt else 4
        m.opt.timestep = 0.02 / c.ticks
        c.stopframes = 100
        c.voltage, c.drop, c.lag = 7.7, 0.1, 4
        c.fr[:] = np.ones(14)
        c.ground[:] = np.ones(6)
        c.compliance[:] = [0.02] * 3
        c.rotation[:] = np.eye(3).ravel()
        if seed:
            r = np.random.default_rng([seed, 1910])

            def u(n=None):
                return r.uniform(-level, level, n)

            amp = [0.45, 1.0, 0.7, 0.65][fam]
            c.lag = int(r.integers(5 if fam == 3 else 3, 7))
            c.imu_lag = int(r.integers(2))
            c.vel_lag = 1
            c.bias[:] = 0.015 * u(14)
            c.rotation[:] = rotation(np.deg2rad(u(3))).ravel()
            c.fr[:] = 1 + 0.10 * u(14)
            m.dof_armature[6::2] *= 1 + 0.10 * u(14)
            m.jnt_range[2::2] *= 1 + 0.3 * u((14, 1))
            c.voltage = 7.7 + 0.3 * u() if fam != 2 else 7.48 + 0.08 * u()
            c.drop = 0.1 + 0.1 * u() if fam != 2 else 0.175 + 0.025 * u()
            f = u(3)
            if fam == 3:
                f = np.sign(f) * (0.72 + 0.28 * abs(f))
            diff = u(3)
            if fam == 1:
                diff = np.sign(diff) * (0.55 + 0.45 * abs(diff))
            delta = 0.18 if fam == 1 else 0.045
            flr = (
                1
                + (0.30 - delta) * f[:, None]
                + delta * diff[:, None] * np.array([1.0, -1.0])
            )
            c.ground[:] = flr.ravel()
            c.compliance[:] = 0.02 + 0.006 * u(3)
            total = 0.82 * (1 + 0.08 * u() if fam != 2 else 1.04 + 0.04 * u())
            part = 1 + 0.05 * u(m.nbody)
            if fam == 2:
                part[10] += 0.08
            m.body_mass[:] *= part
            scale = total / m.body_mass.sum()
            m.body_mass[:] *= scale
            m.body_inertia[:] *= scale * part[:, None]
            m.body_ipos[10] += 0.005 * u(3) * (0.55 if fam != 2 else 1.0)
            axes = np.column_stack((np.deg2rad(u((14, 2)) * amp), np.ones(14)))
            axes /= np.linalg.norm(axes, axis=1)[:, None]
            m.jnt_axis[1:] = np.repeat(axes, 2, axis=0)
            length = 0.001 * amp * u(2)
            if fam == 1:
                length[1] = -length[0]
            m.body_pos[6, 1] += length[0]
            m.body_pos[15, 0] -= length[1]
            pad = 0.0005 * amp * u()
            m.geom_pos[w.feet, 2] += [-pad, pad]
        if alt:
            c.lag = round(c.lag * 1.25)
            c.kp *= 0.96
            c.fr[:] = np.array(c.fr) * 1.04
        w.reset(Case())
        d = self.d = w.d
        if not self.checked:
            ptrs = (P * 11)(
                *[
                    x.ctypes.data
                    for x in (
                        m.geom_friction,
                        m.dof_frictionloss,
                        m.geom_solref,
                        d.qpos,
                        d.ctrl,
                        d.geom_xpos,
                        d.xmat,
                        d.xfrc_applied,
                        d.qfrc_bias,
                        d.qfrc_actuator,
                        d.qfrc_constraint,
                    )
                ]
            )
            code = self.lib.inspect(m._address, d._address, ptrs, ct.sizeof(c))
            if code:
                raise RuntimeError(f"MuJoCo ABI mismatch {code}")
            self.checked = True
        return c

    def run(self, policy, x, params=None, early=False, stopx=0):
        deadline()
        if isinstance(policy, str):
            if policy == "onnx":
                if self.net is None:
                    self.net = callback(Onnx())
                policy = self.net
            elif policy == "fixed":
                policy = callback(lambda obs: np.zeros(14))
            else:
                raise KeyError(policy)
        self.c.stopx = stopx
        x = np.ascontiguousarray(x, dtype=float)
        if x.ndim != 2 or x.shape[1] != 44:
            raise ValueError("inputs")
        y = np.zeros((len(x), 96))
        params = (
            np.ascontiguousarray(params, dtype=float)
            if params is not None
            else np.zeros(1)
        )
        self.state = np.zeros(4096)
        n = self.lib.rollout(
            self.m._address,
            self.d._address,
            self.v.mj_step,
            self.v.mj_contactForce,
            policy,
            ct.byref(self.c),
            params.ctypes.data,
            self.state.ctypes.data,
            x.ctypes.data,
            y.ctypes.data,
            len(x),
            int(early),
        )
        if n <= 0:
            raise RuntimeError(n)
        return y[:n]
