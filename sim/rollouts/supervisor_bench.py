"""Closed-loop evaluator for Fusion v1 (frozen, m02 supervisor, m03 rise damping).

Runs 100% pure-C with zero ONNX or private assets when ``with_onnx_baselines=False``.
Optionally enables full 4-actor comparison (ONNX execution + Q12 + frozen + m02) when
``with_onnx_baselines=True`` and local private assets are staged.
"""

from __future__ import annotations

import ctypes as ct
from pathlib import Path
from typing import Any

import numpy as np

from policies.supervisor.compose import SUPERVISOR_DIR
from policies.verify import sha256_bytes, verify_fusion_freeze

from ..compiler import compile_source, load_library
from ..paths import SIM_ROLLOUTS_DIR, local_dir, q12_walk_source, sitstand_teacher_onnx
from ..scoring import angles
from .full_contact import FullContactSim
from .walk import callback

# Actor names match stored keys in benchmarks/fusion_supervisor_m02.json.gz.
ACTORS: tuple[str, ...] = ("execution", "q12", "frozen", "manual")
PURE_C_ACTORS: tuple[str, ...] = ("frozen", "manual")
DAMPING_ACTORS: tuple[str, ...] = ("execution", "frozen", "m02", "m03")
SUPERVISOR_TASKS: tuple[str, ...] = (
    "steady",
    "reverse",
    "turn",
    "stop",
    "loss",
    "owner",
    "jitter",
    "cycles",
    "push",
    "rise",
    "seat",
    "denied",
    "revoke",
    "push_stand",
)
Q12_WALK_SHA256 = "23a8f4b16298b00ddeb87424b20d08119972c7d048b4a936a4085309e9491f1c"
PTR = ct.c_void_p
BENCH_C: Path = SIM_ROLLOUTS_DIR / "supervisor_bench.c"


def compose_rise_damping_bench_source() -> bytes:
    """Assemble the dual-mode (m02/m03) closed-loop rise-damping benchmark translation unit."""
    frozen_walk, _, _ = verify_fusion_freeze()
    preamble = "\n#define MD_RUNTIME_DAMPING_TOGGLE 1\n#define MD_FIELD_HANDOFF_RESET 1\n"
    body = "\n".join(
        (
            preamble,
            (SUPERVISOR_DIR / "rise_damping.c").read_text(encoding="utf-8"),
            (SUPERVISOR_DIR / "command_supervisor.c").read_text(encoding="utf-8"),
            BENCH_C.read_text(encoding="utf-8"),
        )
    )
    return frozen_walk + body.encode("utf-8")


def compose_supervisor_bench_source() -> bytes:
    """Assemble the standard command-supervisor benchmark translation unit (m02 mode)."""
    frozen_walk, _, _ = verify_fusion_freeze()
    body = "\n".join(
        (
            (SUPERVISOR_DIR / "command_supervisor.c").read_text(encoding="utf-8"),
            BENCH_C.read_text(encoding="utf-8"),
        )
    )
    return frozen_walk + b"\n" + body.encode("utf-8")


def command_stream(name: str, hz: int, seed: int) -> tuple[np.ndarray, np.ndarray]:
    """Generate deterministic real-time command session events and velocity streams."""
    n = {
        "cycles": 1100,
        "rise": 700,
        "seat": 700,
        "denied": 500,
        "revoke": 500,
        "push_stand": 700,
    }.get(name, 350)
    v = np.zeros((n, 3))
    v[50:250, 0] = 0.20
    if name == "push_stand":
        v[:] = 0.0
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
    if name == "push_stand":
        e[120:, 9] = 127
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


def score_supervisor_run(
    name: str,
    y: np.ndarray,
    z: np.ndarray,
    log: np.ndarray,
    v: np.ndarray,
) -> dict[str, Any]:
    """Score one closed-loop command-supervisor rollout (exact match to benchmark metrics)."""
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
    if name == "push_stand":
        passed = bool(
            valid[-40:].all()
            and stopped
            and not fault.any()
            and not (flags & 12).any()
            and (not fall.any() or bool((log[:, 8] > 0).any()))
        )
    else:
        passed = bool(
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


class SupervisorBench:
    """Closed-loop evaluator for Fusion v1 (frozen, m02 supervisor, m03 rise damping)."""

    def __init__(
        self,
        *,
        with_onnx_baselines: bool = False,
        onnx_model: Path | None = None,
        sitstand_model: Path | None = None,
        q12_source: Path | None = None,
    ) -> None:
        walk, sit, lock = verify_fusion_freeze()
        walk_onnx = onnx_model or (local_dir() / "model" / "policy.onnx")
        self.full_sim = FullContactSim(
            onnx_model=walk_onnx if with_onnx_baselines else None,
            walk_source=walk,
        )
        self.frozen = self.full_sim.dll
        self.mod = load_library(
            compile_source("fusion_supervisor_bench", compose_supervisor_bench_source())
        )
        self.damping_mod = load_library(
            compile_source("fusion_rise_damping_bench", compose_rise_damping_bench_source())
        )
        for m in (self.mod, self.damping_mod):
            m.tune.argtypes = [PTR]
            m.tune.restype = None
            m.tune(self.full_sim.gains.ctypes.data)
            m.setup.argtypes = [ct.c_int] + [PTR] * 7
            m.setup.restype = None
            m.gate_only.argtypes = [PTR, PTR, ct.c_int]
        self.seat = load_library(compile_source("fusion_supervisor_seat", sit))

        libs = [self.mod, self.damping_mod, self.frozen, self.seat]
        self.q12: ct.CDLL | None = None
        self.nnseat: Any = None
        if with_onnx_baselines:
            q_path = q12_source or q12_walk_source()
            q_bytes = q_path.read_bytes()
            if sha256_bytes(q_bytes) != Q12_WALK_SHA256:
                raise ValueError("Q12 walk source SHA-256 mismatch")
            self.q12 = load_library(compile_source("fusion_supervisor_q12", q_bytes))
            libs.append(self.q12)
            sit_path = sitstand_model or sitstand_teacher_onnx()
            if sha256_bytes(sit_path.read_bytes()) != lock["sit_teacher"]:
                raise ValueError("Sitstand teacher ONNX SHA-256 mismatch")
            self.nnseat = _load_sitstand_callback(sit_path)

        for lib in libs:
            lib.duck_check.argtypes = [PTR, ct.c_int]
            if lib.duck_check(self.full_sim.params.ctypes.data, self.full_sim.params.size) != 1:
                raise ValueError("Controller rejected constants.bin")
        self.onnx_execution = self.full_sim.policies.get("execution")
        self.full_sim.policies.update(dict.fromkeys(ACTORS, self.mod.trial))
        self.full_sim.policies.update({"m02": self.damping_mod.trial, "m03": self.damping_mod.trial})

    def run_variant(
        self,
        *,
        variant: str = "m03",
        task: str = "steady",
        hz: int = 50,
        seed: int = 0,
        surface: str = "wood",
        impulse: float = 0.0,
        direction: int = 0,
        preview: list[np.ndarray] | None = None,
    ) -> dict[str, Any]:
        """Run one pure-C Fusion rollout (``frozen``, ``m02``, or ``m03``) with zero ONNX."""
        if variant not in ("frozen", "m02", "m03"):
            raise ValueError(f"Unsupported variant: {variant}")
        if task not in SUPERVISOR_TASKS:
            raise ValueError(f"Unsupported task: {task}")
        e, v = command_stream(task, hz, seed)
        push_tick = 50 if task == "push_stand" else 120
        base_task = "stand" if task == "push_stand" else "walk"
        case = (seed, base_task, surface, push_tick, direction, "hit", impulse)
        log = np.zeros((len(e), 10))

        if variant == "frozen":
            lib, actor_idx, actor_name = self.mod, 2, "frozen"
        elif variant == "m02":
            lib, actor_idx, actor_name = self.damping_mod, 3, "m02"
        else:
            lib, actor_idx, actor_name = self.damping_mod, 4, "m03"

        lib.setup(
            actor_idx,
            e.ctypes.data,
            log.ctypes.data,
            self.frozen.candidate,
            self.frozen.candidate,
            self.seat.duck_action,
            self.seat.brake_transfer,
            self.frozen.task_r,
        )

        def zero_cmd(x: np.ndarray, *_args: Any) -> None:
            x[:, :3] = 0

        y, z, _, _, x_last, *_ = self.full_sim.simulate(
            case,
            actor_name,
            length=len(e),
            extra=zero_cmd,
            preview=preview,
        )
        metrics = score_supervisor_run(task, y, z, log, v)
        metrics["ticks"] = len(y)
        metrics["mass_g"] = round(float(self.full_sim.sim.m.body_mass.sum() * 1000), 4)
        return {
            "variant": variant,
            "task": task,
            "hz": hz,
            "seed": seed,
            "surface": surface,
            "impulse": impulse,
            "direction": direction,
            "inputs": sha256_bytes(e.tobytes() + x_last.tobytes() + v.tobytes()),
            "metrics": metrics,
        }

    def run_pure_c_job(self, job: list[Any] | tuple[Any, ...]) -> dict[str, Any]:
        """Run the 2 pure-C Fusion actors (``frozen`` and ``manual``/m02) for a benchmark job."""
        name, hz, seed, floor, impulse, direction = job
        e, v = command_stream(name, hz, seed)
        case = (seed, "walk", floor, 120, direction, "hit", impulse)
        rows: dict[str, Any] = {}
        x_last = np.empty(0)
        for i, actor in ((2, "frozen"), (3, "manual")):
            log = np.zeros((len(e), 10))
            self.mod.setup(
                i,
                e.ctypes.data,
                log.ctypes.data,
                self.frozen.candidate,
                self.frozen.candidate,
                self.seat.duck_action,
                self.seat.brake_transfer,
                self.frozen.task_r,
            )

            def zero_cmd(x: np.ndarray, *_args: Any) -> None:
                x[:, :3] = 0

            y, z, _, _, x_last, *_ = self.full_sim.simulate(
                case,
                actor,
                length=len(e),
                extra=zero_cmd,
            )
            rows[actor] = score_supervisor_run(name, y, z, log, v)
        return {
            "job": list(job),
            "inputs": sha256_bytes(e.tobytes() + x_last.tobytes() + v.tobytes()),
            "rows": rows,
        }

    def run_job(self, job: list[Any] | tuple[Any, ...]) -> dict[str, Any]:
        """Run all 4 benchmark actors (requires ``with_onnx_baselines=True``)."""
        if self.q12 is None or self.nnseat is None:
            raise RuntimeError(
                "SupervisorBench.run_job requires with_onnx_baselines=True for 4-actor baselines"
            )
        name, hz, seed, floor, impulse, direction = job
        e, v = command_stream(name, hz, seed)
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

            y, z, _, _, x_last, *_ = self.full_sim.simulate(
                case,
                actor,
                length=len(e),
                extra=zero_cmd,
            )
            rows[actor] = score_supervisor_run(name, y, z, log, v)
        return {
            "job": list(job),
            "inputs": sha256_bytes(e.tobytes() + x_last.tobytes() + v.tobytes()),
            "rows": rows,
        }
