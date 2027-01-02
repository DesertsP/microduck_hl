"""Fusion manual (m02) & predictive rise-braking (m03) C composition and closed-loop runner.

Cleanly replaces ``fusion_manual/brake_build.py`` and ``fusion_manual/run.py`` using
``csrc/manual/``, ``policies/fusion_v1/``, and ``microduck.sim_engine.full_contact``.
"""

from __future__ import annotations

import ctypes as ct
from pathlib import Path
from typing import Any

import numpy as np

from ..compiler import compile_source, load_library
from ..eval.scoring import angles
from ..integrity import sha256_bytes, verify_fusion_freeze
from ..paths import MANUAL_CSRC_ROOT, local_dir, q12_walk_source, sitstand_teacher_onnx
from ..sim_engine.core import callback
from ..sim_engine.full_contact import FullContactLab

ACTORS: tuple[str, ...] = ("execution", "q12", "frozen", "manual")
BRAKE_ACTORS: tuple[str, ...] = ("execution", "frozen", "m02", "m03")
Q12_WALK_SHA256 = "23a8f4b16298b00ddeb87424b20d08119972c7d048b4a936a4085309e9491f1c"
PTR = ct.c_void_p


def compose_manual_overlay(*, enable_brake: bool = True, supervised_lease: bool = False) -> str:
    """Assemble the manual controller C fragment with clean compile-time preprocessor switches."""
    defines: list[str] = []
    if enable_brake:
        defines.append("#define MD_ENABLE_RISE_BRAKE 1")
    if supervised_lease:
        defines.append("#define MD_SUPERVISED_RISE_LEASE 1")
    parts = [("\n".join(defines) + "\n") if defines else ""]
    if enable_brake:
        parts.append((MANUAL_CSRC_ROOT / "brake.c").read_text(encoding="utf-8"))
    parts.append((MANUAL_CSRC_ROOT / "manual.c").read_text(encoding="utf-8"))
    return "\n".join(parts)


def compose_brake_bench_source() -> bytes:
    """Assemble the dual-mode (m02/m03) closed-loop brake benchmark translation unit."""
    frozen_walk, _, _ = verify_fusion_freeze()
    preamble = "\n#define MD_RUNTIME_BRAKE_TOGGLE 1\n#define MD_FIELD_HANDOFF_RESET 1\n"
    body = "\n".join(
        (
            preamble,
            (MANUAL_CSRC_ROOT / "brake.c").read_text(encoding="utf-8"),
            (MANUAL_CSRC_ROOT / "manual.c").read_text(encoding="utf-8"),
            (MANUAL_CSRC_ROOT / "bench.c").read_text(encoding="utf-8"),
        )
    )
    return frozen_walk + body.encode("utf-8")


def compose_manual_bench_source() -> bytes:
    """Assemble the standard manual benchmark translation unit (m02 without field reset)."""
    frozen_walk, _, _ = verify_fusion_freeze()
    body = "\n".join(
        (
            (MANUAL_CSRC_ROOT / "manual.c").read_text(encoding="utf-8"),
            (MANUAL_CSRC_ROOT / "bench.c").read_text(encoding="utf-8"),
        )
    )
    return frozen_walk + b"\n" + body.encode("utf-8")


def pad_stream(name: str, hz: int, seed: int) -> tuple[np.ndarray, np.ndarray]:
    """Generate deterministic hand-controller Pad events and commanded velocity arrays."""
    n = {"cycles": 1100, "rise": 700, "seat": 700, "denied": 500, "revoke": 500}.get(name, 350)
    v = np.zeros((n, 3))
    v[50:250, 0] = 0.20
    if name == "cycles":
        v[:] = 0
        for i in range(100):
            v[50 + 10 * i : 55 + 10 * i, 0] = 0.2
    if name == "reverse":
        v[150:250, 0] = -0.16
    if name == "turn":
        v[50:250] = (0.13, -0.04, 1.3)
    if name == "stop":
        v[120:165] = 0
    if name == "loss":
        v[120:175] = 0
    if name == "owner":
        v[120:155] = 0
    if name == "rise":
        v[50:440, 0] = 0.2
        v[490:640, 0] = 0.2
    if name == "seat":
        v[:] = 0
        v[510:640, 0] = 0.2
    e = np.zeros((n, 12))
    e[:, 2:4] = 1
    e[:, 9] = 31
    if name == "rise":
        e[190:, 9] = 127
    if name == "revoke":
        e[190:215, 9] = 127
    if name == "seat":
        e[100, 10] = 1
        e[100:451, 11] = 1
        e[100:451, 9] = 95
    if name == "stop":
        e[120:125, 4] = 1
    if name == "owner":
        e[120:, 2] = 2
    if name == "loss":
        e[125:155, 3] = 0
    rng = np.random.default_rng(seed)
    pending: dict[int, list[tuple[int, int, np.ndarray]]] = {}
    for seq, ms in enumerate(range(20, n * 20 + 1, 1000 // hz), 1):
        t = (ms - 1) // 20
        if name == "loss" and 120 <= t < 155:
            continue
        delay = int(rng.choice([0, 0, 0, 1, 2, 3])) if name == "jitter" and t > 5 else 0
        if name == "jitter" and t % 17 == 0 and t > 5:
            continue
        pending.setdefault(t + delay, []).append((ms, seq, v[t]))
    sample: tuple[int, int, np.ndarray] = (0, 0, np.zeros(3))
    for t in range(n):
        if t in pending:
            sample = max(pending[t], key=lambda item: item[1])
        e[t, :2] = sample[:2]
        e[t, 6:9] = sample[2]
    return e, v


def score_manual(
    name: str,
    y: np.ndarray,
    z: np.ndarray,
    log: np.ndarray,
    v: np.ndarray,
) -> dict[str, Any]:
    """Score one closed-loop hand-controller rollout (exact match to archived metrics)."""
    flags = y[:, 15].astype(int)
    tilt, yaw = angles(y)
    low = (z[:, :, 9] < 0.07).any(1)
    tipped = (z[:, :, 10] < 2**-0.5).any(1)
    raw = low | tipped | ((flags & 2) != 0)
    fall = raw.copy()
    if name == "seat":
        exempt = (log[:, 6] > 0) & (np.arange(len(y)) >= 150)
        fall[exempt] = tipped[exempt] | (tilt[exempt] > 45)
    moving = np.linalg.norm(v, axis=1) > 0.001
    req = np.linalg.norm(log[:, :3], axis=1) > 0.001
    valid = (tilt <= 18) & ~fall
    xy = y[:, 0] + 1j * y[:, 1]
    disp = np.diff(xy) * np.exp(-1j * yaw[:-1])
    cmd = v[:-1, 0] + 1j * v[:-1, 1]
    delta = (
        np.diff(yaw) * np.sign(v[:-1, 2])
        if name == "turn"
        else ((disp * cmd.conj()).real / np.maximum(1e-8, abs(cmd)))
    )
    demand = abs(v[:-1, 2]) if name == "turn" else abs(cmd)

    def gain(start: int, end: int) -> float:
        good = valid[1:] & valid[:-1]
        return round(
            float(np.sum((delta * good)[start:end]) / max(1e-8, 0.02 * sum(demand[start:end]))),
            4,
        )

    gains = [gain(0, len(y))]
    if name == "reverse":
        gains = [gain(50, 150), gain(150, 250)]
    if name == "rise":
        gains = [gain(490, 640)]
    if name in ("stop", "owner", "loss"):
        gains = [gain(50, 120), gain(175, 250)]
    refuse = log[:, 3] != 0
    fault = log[:, 3] == 2
    stopped = abs(xy[-1] - xy[-41]) < 0.025 and abs(yaw[-1] - yaw[-41]) < 0.15
    handoff = name != "seat" or (
        sum(log[:, 6]) == 350
        and not refuse[100:451].any()
        and low[150:450].any()
        and valid[480:500].all()
    )
    passed = (
        not (fall.any() or refuse.any() or (flags & 12).any())
        and handoff
        and stopped
        and min(gains) >= 0.4
    )

    def first(mask: np.ndarray) -> int:
        return int(np.argmax(mask)) if mask.any() else -1

    recovered = first(log[:, 8] > 0)
    service = (
        bool(
            fall.any()
            and valid[-25:].all()
            and min(gains) >= 0.4
            and stopped
            and not fault.any()
            and not refuse[490:].any()
        )
        if name == "rise"
        else None
    )
    return {
        "fall": first(fall),
        "raw": first(raw),
        "fault": first(fault),
        "wait": int(sum(log[:, 3] == 1)),
        "service": service,
        "max_tilt": round(float(tilt.max()), 3),
        "reason": int(log[-1, 5]),
        "clip": int(sum(flags & 1)),
        "hard": first((flags & 12) != 0),
        "refused": int(sum(refuse)),
        "gains": gains,
        "stop": bool(stopped),
        "pass_case": bool(passed),
        "missed": int(sum(moving & ~req)),
        "extra": int(sum(~moving & req)),
        "handoff": bool(handoff),
        "recovered": recovered,
        "relapse": bool(recovered >= 0 and fall[recovered:].any()),
        "rise_started": first((log[:, 4] == 2) | (log[:, 4] == 5)),
        "after_revoke": int(sum(log[215:, 3] == 0)) if name == "revoke" else None,
        "after_loss": int(sum(req[124:175])) if name == "loss" else None,
        "held_after": int(sum(req[recovered:440])) if recovered >= 0 and name == "rise" else None,
        "end_up": bool(valid[-25:].all()),
        "trajectory": sha256_bytes(y.tobytes()),
        "control": sha256_bytes(log.tobytes()),
    }


def _load_sitstand_callback(path: Path) -> Any:
    import onnxruntime as ort

    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 1
    session = ort.InferenceSession(path.read_bytes(), opts, providers=["CPUExecutionProvider"])
    return callback(lambda obs: session.run(["actions"], {"obs": obs[None]})[0][0])


class ManualBench:
    """Self-contained closed-loop evaluator for Fusion manual (m02) and brake (m03)."""

    def __init__(
        self,
        *,
        with_onnx_baselines: bool = True,
        onnx_model: Path | None = None,
        sitstand_model: Path | None = None,
        q12_source: Path | None = None,
    ) -> None:
        walk, sit, lock = verify_fusion_freeze()
        walk_onnx = onnx_model or (local_dir() / "model" / "policy.onnx")
        self.lab = FullContactLab(
            onnx_model=walk_onnx if with_onnx_baselines else None,
            walk_source=walk,
        )
        self.frozen = self.lab.dll
        self.mod = load_library(compile_source("microduck_manual", compose_manual_bench_source()))
        self.mod.tune.argtypes = [PTR]
        self.mod.tune.restype = None
        self.mod.tune(self.lab.gains.ctypes.data)
        self.mod.setup.argtypes = [ct.c_int] + [PTR] * 7
        self.mod.setup.restype = None
        self.mod.gate_only.argtypes = [PTR, PTR, ct.c_int]
        self.seat = load_library(compile_source("microduck_manual_seat", sit))

        libs = [self.mod, self.frozen, self.seat]
        self.q12: ct.CDLL | None = None
        self.nnseat: Any = None
        if with_onnx_baselines:
            q_path = q12_source or q12_walk_source()
            q_bytes = q_path.read_bytes()
            if sha256_bytes(q_bytes) != Q12_WALK_SHA256:
                raise ValueError("Q12 walk source SHA-256 mismatch")
            self.q12 = load_library(compile_source("microduck_manual_q12", q_bytes))
            libs.append(self.q12)
            sit_path = sitstand_model or sitstand_teacher_onnx()
            if sha256_bytes(sit_path.read_bytes()) != lock["sit_teacher"]:
                raise ValueError("Sitstand teacher ONNX SHA-256 mismatch")
            self.nnseat = _load_sitstand_callback(sit_path)

        for lib in libs:
            lib.duck_check.argtypes = [PTR, ct.c_int]
            if lib.duck_check(self.lab.params.ctypes.data, self.lab.params.size) != 1:
                raise ValueError("Controller rejected constants.bin")
        self.onnx_execution = self.lab.policies.get("execution")
        self.lab.policies.update(dict.fromkeys(ACTORS, self.mod.trial))

    def run_job(self, job: list[Any] | tuple[Any, ...]) -> dict[str, Any]:
        if self.q12 is None or self.nnseat is None:
            raise RuntimeError("ManualBench requires with_onnx_baselines=True for full 4-actor jobs")
        name, hz, seed, floor, impulse, direction = job
        e, v = pad_stream(name, hz, seed)
        case = (seed, "walk", floor, 120, direction, "hit", impulse)
        rows: dict[str, Any] = {}
        x_last = np.empty(0)
        for i, actor in enumerate(ACTORS):
            log = np.zeros((len(e), 10))
            self.mod.setup(
                i,
                e.ctypes.data,
                log.ctypes.data,
                self.onnx_execution if i == 0 else self.q12.duck_step,
                self.nnseat,
                self.q12.duck_action if i == 1 else self.seat.duck_action,
                self.seat.brake_transfer,
                self.frozen.task_r,
            )

            def zero_cmd(x: np.ndarray, *_args: Any) -> None:
                x[:, :3] = 0

            y, z, _, _, x_last, *_ = self.lab.simulate(
                case,
                actor,
                length=len(e),
                extra=zero_cmd,
            )
            rows[actor] = score_manual(name, y, z, log, v)
        return {
            "job": list(job),
            "inputs": sha256_bytes(e.tobytes() + x_last.tobytes() + v.tobytes()),
            "rows": rows,
        }
