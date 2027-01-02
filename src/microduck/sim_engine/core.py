"""Core C-engine MuJoCo rollout simulator (exact ABI match to ``csrc/engine/engine.c``)."""

from __future__ import annotations

import ctypes as ct
from pathlib import Path
from typing import Any

import numpy as np

from ..compiler import compile_file, load_library, mujoco_shared_library
from ..eval.scoring import angles, sliding, support, switches
from ..paths import ENGINE_CSRC_ROOT
from ..physics import PROFILES, MicroduckWorld, SimCase

D = ct.c_double
P = ct.c_void_p
Controller = ct.CFUNCTYPE(ct.c_int, P, P, ct.POINTER(D), ct.POINTER(D))

FIELDS: dict[str, int] = {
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

KEYS: tuple[str, ...] = (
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
)


class Config(ct.Structure):
    _fields_ = [(k, D * n if n != 1 else D) for k, n in FIELDS.items()]


def callback(fn: Any) -> Any:
    """Wrap a Python callable ``obs[61] -> raw[14]`` as a C ``Controller`` callback."""

    @Controller
    def wrap(p: Any, s: Any, obs: Any, a: Any) -> int:
        try:
            x = fn(np.ctypeslib.as_array(obs, shape=(61,)).astype("f"))
            np.ctypeslib.as_array(a, shape=(14,))[:] = x
            return 0
        except Exception:  # noqa: BLE001 - never unwind Python exceptions across C ABI
            return 1

    return wrap


def inputs(
    seed: int,
    task: str | int = "short",
    vx: float = 0.2,
    noise: bool = True,
) -> tuple[np.ndarray, list[tuple[int, int, int, float]]]:
    """Generate deterministic 44-column command, push, and sensor-noise input streams."""
    r = np.random.default_rng([seed, 731])
    stops: list[tuple[int, int, int, float]] = []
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
            stops.append((n, n + duration, n + duration + pause, float(r.choice([0.16, 0.2]))))
            n += duration + pause
    else:
        n = int(task)
    x = np.zeros((n, 44))
    if task == "stand":
        ang = np.concatenate([r.permutation(8) for _ in range(8)])[:60] * np.pi / 4
        for i, a in enumerate(ang):
            x[250 + 500 * i : 255 + 500 * i, 7:9] = 0.9 * np.array([np.cos(a), np.sin(a)])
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


def rotation(euler_rad: np.ndarray) -> np.ndarray:
    """ZYX rotation matrix for small IMU mounting misalignments."""
    x_s, y_s, z_s = np.sin(euler_rad)
    a, b, c = np.cos(euler_rad)
    return np.array(
        [
            [b * c, c * y_s * x_s - z_s * a, c * y_s * a + z_s * x_s],
            [b * z_s, z_s * y_s * x_s + c * a, z_s * y_s * a - c * x_s],
            [-y_s, b * x_s, b * a],
        ]
    )


class Sim:
    """High-speed C rollout driver backed by ``MicroduckWorld`` and ``csrc/engine/engine.c``."""

    def __init__(
        self,
        physics: dict[str, Any] | None = None,
        engine: Path | None = None,
        library: Path | None = None,
    ) -> None:
        self.w = w = MicroduckWorld(physics)
        self.m = m = w.m
        self.d = w.d
        self.c = Config()
        self.state = np.zeros(4096)
        lib_path = library or mujoco_shared_library()
        eng_path = engine or compile_file(ENGINE_CSRC_ROOT / "engine.c", mujoco_headers=True)
        self.v = load_library(lib_path)
        self.lib = load_library(eng_path)
        self.lib.inspect.argtypes = [P, P, P, ct.c_int]
        self.lib.rollout.argtypes = [P] * 10 + [ct.c_int, ct.c_int]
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

    def reset(
        self,
        seed: int = 0,
        fam: int = 0,
        profile: str = "export",
        level: float = 1.0,
        alt: bool = False,
    ) -> Config:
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

            def u(n: Any = None) -> Any:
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
            flr = 1 + (0.30 - delta) * f[:, None] + delta * diff[:, None] * np.array([1.0, -1.0])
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
        w.reset(SimCase())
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

    def run(
        self,
        policy: Any,
        x: np.ndarray,
        params: np.ndarray | None,
        stopx: float = 0,
    ) -> np.ndarray:
        self.c.stopx = stopx
        x = np.ascontiguousarray(x, dtype=float)
        if x.ndim != 2 or x.shape[1] != 44:
            raise ValueError("inputs must have shape (N, 44)")
        y = np.zeros((len(x), 96))
        p_arr = np.ascontiguousarray(params, dtype=float) if params is not None else np.zeros(1)
        self.state = np.zeros(4096)
        n = self.lib.rollout(
            self.m._address,
            self.d._address,
            self.v.mj_step,
            self.v.mj_contactForce,
            policy,
            ct.byref(self.c),
            p_arr.ctypes.data,
            self.state.ctypes.data,
            x.ctypes.data,
            y.ctypes.data,
            len(x),
            0,
        )
        if n <= 0:
            raise RuntimeError(f"C rollout failed with code {n}")
        return y[:n]


SINGLE: dict[str, tuple[float, float, float]] = {
    "forward": (0.16, 0.0, 0.0),
    "back": (-0.16, 0.0, 0.0),
    "left": (0.0, 0.16, 0.0),
    "right": (0.0, -0.16, 0.0),
    "ccw": (0.0, 0.0, 1.0),
    "cw": (0.0, 0.0, -1.0),
    "arcL": (0.16, 0.0, 0.8),
    "arcR": (0.16, 0.0, -0.8),
    "mixL": (0.14, 0.1, 0.65),
    "mixR": (-0.14, -0.1, -0.65),
}

MULTI: dict[str, list[str]] = {
    "reverse": ["forward", "back", "forward"],
    "lateral": ["left", "right", "left"],
    "pivot": ["ccw", "cw", "ccw"],
    "blend": ["arcL", "mixR", "right", "ccw", "forward"],
}


def generate(
    seed: int, name: str
) -> tuple[np.ndarray, list[tuple[int, int, tuple[float, float, float]]]]:
    cmds = [SINGLE[name]] if name in SINGLE else [SINGLE[k] for k in MULTI[name]]
    n = 200 if len(cmds) == 1 else 125
    x, _ = inputs(seed, 150 + n * len(cmds), 0.0, noise=bool(seed))
    segments = []
    for i, cmd in enumerate(cmds):
        j = 50 + n * i
        x[j : j + n, :3] = cmd
        segments.append((j, j + n, cmd))
    return x, segments


def assess_motion(
    y: np.ndarray,
    segments: list[tuple[int, int, tuple[float, float, float]]],
) -> dict[str, Any]:
    tilt, yaw = angles(y)
    mask = int(np.bitwise_or.reduce(y[:, 15].astype(int)))
    hard = [
        key
        for i, key in enumerate(["limit", "fall", "support", "solver", "invalid"])
        if mask & (1 << i)
    ]
    slip = sliding(y)
    if slip > 0.05:
        hard.append("slide")
    reasons: set[str] = set()
    details: list[dict[str, Any]] = []
    feet = support(y)
    pos = y[:, 0] + 1j * y[:, 1]
    local = np.diff(pos) * np.exp(-0.5j * (yaw[:-1] + yaw[1:]))
    for a, b, cmd in segments:
        if len(y) < b:
            break
        delta = local[a - 1 : b - 1].sum()
        steps = switches(feet[a:b])
        if steps < (4 if b - a == 200 else 2):
            reasons.add("steps")
        if abs(delta) > 0.03 and not feet[a:b].any():
            hard.append("no_lift")
        dis = [float(delta.real), float(delta.imag), float(yaw[b - 1] - yaw[a - 1])]
        gains: list[float | None] = []
        for q, d, k in zip(cmd, dis, ("vx", "vy", "w"), strict=True):
            if q:
                gain = float(d / (q * (b - a) * 0.02))
                if not 0.4 <= gain <= 1.8:
                    reasons.add(k)
                gains.append(gain)
            else:
                gains.append(None)
                bound = float(np.deg2rad(20)) if k == "w" else 0.15
                if abs(d) > bound:
                    reasons.add(k + "_drift")
        details.append({"actual": dis, "gain": gains, "steps": steps})
    j = segments[-1][1]
    stop: float | None = None
    if len(y) == j + 100:
        stop = float(abs(pos[j:] - pos[j - 1]).max())
        if stop > 0.05:
            reasons.add("brake")
        if not np.all(y[-25:, 7:9] >= 0.2):
            reasons.add("both_feet")
        if float(abs(pos[-25:] - pos[-26]).max()) > 0.01:
            reasons.add("settle")
    else:
        reasons.add("truncated")
    return {
        "hard": sorted(set(hard)),
        "errors": sorted(reasons),
        "success": not (hard or reasons),
        "segments": details,
        "ticks": len(y),
        "stop": stop,
        "slip": slip,
        "tilt": float(tilt.max()),
        "jump": float(abs(np.diff(y[:, 64:78], axis=0)).max(initial=0)),
        "over_ticks": int(np.count_nonzero(y[:, 15].astype(int) & 1)),
        "contact_frames": int(np.any(y[:, 9:11], axis=1).sum()),
    }
