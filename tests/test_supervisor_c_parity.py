"""C11 command-supervisor & rise-damping ABI regressions and bit-exact parity vs ``main``."""

from __future__ import annotations

import ctypes as ct
import subprocess

import numpy as np
import pytest

from policies.supervisor.compose import compose_supervisor_overlay
from policies.verify import FUSION_V1_DIR, REPO_ROOT, verify_fusion_freeze, verify_g37_gains
from sim.compiler import compile_source, load_library
from sim.paths import SIM_ROLLOUTS_DIR
from sim.rollouts.supervisor_bench import compose_rise_damping_bench_source

C_INT, C_LONG, C_DOUBLE, C_PTR = ct.c_int, ct.c_longlong, ct.c_double, ct.c_void_p


class CPad(ct.Structure):
    _fields_ = (
        [(k, C_LONG) for k in ("now", "sent", "seq")]
        + [(k, C_INT) for k in ("owner", "authorized", "stop", "emergency")]
        + [("v", C_DOUBLE * 3)]
    )


class CManual(ct.Structure):
    _fields_ = (
        [(k, C_LONG) for k in ("clock", "sent", "seq", "barrier")]
        + [(k, C_INT) for k in ("owner", "armed", "fault")]
        + [("target", C_DOUBLE * 3)]
    )


class CSession(ct.Structure):
    _fields_ = [
        ("pad", CManual),
        ("seat", C_DOUBLE * 4096),
        ("sitting", C_INT),
        ("button", C_INT),
        ("up", C_INT),
    ]


@pytest.fixture(scope="module")
def supervisor_libs() -> tuple[ct.CDLL, ct.CDLL, np.ndarray]:
    walk, sit, _ = verify_fusion_freeze()
    gains = np.array(verify_g37_gains(), dtype="<f8")
    params = np.fromfile(FUSION_V1_DIR / "constants.bin", dtype="<f8")

    bench_code = (SIM_ROLLOUTS_DIR / "supervisor_bench.c").read_text(encoding="utf-8")
    sup_code = compose_supervisor_overlay(enable_rise_damping=False)
    mod = load_library(
        compile_source("test_sup_m02", walk + b"\n" + (sup_code + bench_code).encode("utf-8"))
    )
    seat = load_library(compile_source("test_sup_seat", sit))
    for lib in (mod, seat):
        lib.duck_check.argtypes = [C_PTR, C_INT]
        assert lib.duck_check(params.ctypes.data, params.size) == 1
    mod.tune.argtypes = [C_PTR]
    mod.tune(gains.ctypes.data)
    mod.gate_only.argtypes = [C_PTR, C_PTR, C_INT]
    mod.manual_step.argtypes = [C_PTR] * 6 + [C_INT] * 3 + [C_PTR] * 2
    return mod, seat, params


def test_session_fits_robotd_slot() -> None:
    assert ct.sizeof(CSession) <= 4200 * ct.sizeof(C_DOUBLE)


def test_command_lease_timeout_and_neutral_rearm(
    supervisor_libs: tuple[ct.CDLL, ct.CDLL, np.ndarray],
) -> None:
    mod, _, _ = supervisor_libs
    ctx = CSession()
    pad = CPad(20, 20, 1, 7, 1, 0, 0)

    def gate(
        t: int, v: float = 0.0, seq: int | None = None, sent: int | None = None, rc: int = 0
    ) -> float:
        pad.now = t
        pad.sent = t if sent is None else sent
        pad.seq = t if seq is None else seq
        pad.v[0] = v
        assert mod.gate_only(ct.byref(ctx.pad), ct.byref(pad), 0) == rc
        return float(ctx.pad.target[0])

    gate(20)
    assert gate(40, 0.2) == 0.2
    assert gate(100, -0.1, 40, 40) == 0.2
    assert gate(120, -0.1, 39, 30) == 0.2
    assert gate(140, 0.2, 40, 40) == 0.0
    assert gate(160, 0.2) == 0.0
    assert gate(180, 0.0, sent=130) == 0.0
    assert gate(200, 0.2) == 0.0
    gate(220)
    assert gate(240, 0.2) == 0.2


def test_emergency_imu_and_seat_revocation(
    supervisor_libs: tuple[ct.CDLL, ct.CDLL, np.ndarray],
) -> None:
    mod, seat, params = supervisor_libs

    def fresh() -> tuple[
        CPad, CSession, ct.Array[ct.c_double], ct.Array[ct.c_double], ct.Array[ct.c_double]
    ]:
        o = (C_DOUBLE * 61)()
        o[5] = -1.0
        return (
            CPad(20, 20, 1, 7, 1, 0, 0),
            CSession(),
            (C_DOUBLE * 4096)(),
            o,
            (C_DOUBLE * 14)(*([99.0] * 14)),
        )

    pad, ctx, s, o, u = fresh()
    pad.emergency = 1
    assert (
        mod.manual_step(
            ct.byref(ctx),
            params.ctypes.data,
            s,
            o,
            u,
            ct.byref(pad),
            31,
            0,
            0,
            seat.duck_action,
            seat.brake_transfer,
        )
        == 2
    )
    pad.emergency = 0
    assert (
        mod.manual_step(
            ct.byref(ctx),
            params.ctypes.data,
            s,
            o,
            u,
            ct.byref(pad),
            31,
            0,
            0,
            seat.duck_action,
            seat.brake_transfer,
        )
        == 2
    )
    assert list(u) == [99.0] * 14

    pad, ctx, s, o, u = fresh()
    o[5] = 0.0
    assert (
        mod.manual_step(
            ct.byref(ctx),
            params.ctypes.data,
            s,
            o,
            u,
            ct.byref(pad),
            31,
            0,
            0,
            seat.duck_action,
            seat.brake_transfer,
        )
        == 2
    )
    assert list(u) == [99.0] * 14

    pad, ctx, s, o, u = fresh()
    assert (
        mod.manual_step(
            ct.byref(ctx),
            params.ctypes.data,
            s,
            o,
            u,
            ct.byref(pad),
            95,
            1,
            1,
            seat.duck_action,
            seat.brake_transfer,
        )
        == 0
    )
    assert ctx.sitting == 1
    assert (
        mod.manual_step(
            ct.byref(ctx),
            params.ctypes.data,
            s,
            o,
            u,
            ct.byref(pad),
            95,
            0,
            0,
            seat.duck_action,
            seat.brake_transfer,
        )
        == 2
    )


def test_refactored_c_bit_exact_parity_against_main() -> None:
    """Refactored supervisor + rise-damping C must match ``main`` to 0.0 across m02/m03."""
    check = subprocess.run(
        ["git", "-C", str(REPO_ROOT), "rev-parse", "--verify", "main:fusion_manual/manual.c"],
        capture_output=True,
        text=True,
    )
    if check.returncode != 0:
        pytest.skip("Git ref main:fusion_manual/manual.c not available in shallow checkout")

    walk, sit, _ = verify_fusion_freeze()
    gains = np.array(verify_g37_gains(), dtype="<f8")
    params = np.fromfile(FUSION_V1_DIR / "constants.bin", dtype="<f8")

    orig_manual = subprocess.check_output(
        ["git", "-C", str(REPO_ROOT), "show", "main:fusion_manual/manual.c"], text=True
    )
    orig_brake = subprocess.check_output(
        ["git", "-C", str(REPO_ROOT), "show", "main:fusion_manual/brake.c"], text=True
    )
    orig_bench = subprocess.check_output(
        ["git", "-C", str(REPO_ROOT), "show", "main:fusion_manual/bench.c"], text=True
    )

    orig_m03_manual = (
        orig_brake + orig_manual.replace("return rise_flow(", "return damped_rise(")
    ).replace("return damped_rise(", "return (brake_enabled?damped_rise:rise_flow)(")
    orig_m03_bench = orig_bench.replace(
        "if(b.actor==3){",
        "if(b.actor>=3){\n"
        "        if(s[3753]){\n"
        "            memset(s,0,4096*sizeof(double));\n"
        "            memset(c,0,sizeof(*c));\n"
        "        }",
    ).replace("b.actor=actor;", "brake_enabled=actor==4;b.actor=actor;")
    orig_combined = (
        walk + b"\nstatic int brake_enabled;\n" + (orig_m03_manual + orig_m03_bench).encode("utf-8")
    )

    orig_lib = load_library(compile_source("test_parity_orig_damp", orig_combined))
    new_lib = load_library(
        compile_source("test_parity_new_damp", compose_rise_damping_bench_source())
    )
    seat_lib = load_library(compile_source("test_parity_seat", sit))

    for lib in (orig_lib, new_lib):
        lib.tune.argtypes = [C_PTR]
        lib.tune(gains.ctypes.data)
        lib.setup.argtypes = [C_INT] + [C_PTR] * 7
        lib.trial.argtypes = [C_PTR] * 4
        lib.trial.restype = C_INT

    rng = np.random.default_rng(20270102)
    for actor in (3, 4):
        ticks = 120
        events = np.zeros((ticks, 12), dtype="<f8")
        for t in range(ticks):
            events[t, 0] = 20 * (t + 1)
            events[t, 1] = t + 1
            events[t, 2] = 7
            events[t, 3] = 1
            events[t, 9] = 127
            if 5 < t < 60:
                events[t, 6:9] = [0.15, -0.02, 0.2]
        log_o = np.zeros((ticks, 10), dtype="<f8")
        log_n = np.zeros((ticks, 10), dtype="<f8")
        orig_lib.setup(
            actor,
            events.ctypes.data,
            log_o.ctypes.data,
            orig_lib.candidate,
            orig_lib.candidate,
            seat_lib.duck_action,
            seat_lib.brake_transfer,
            orig_lib.task_r,
        )
        new_lib.setup(
            actor,
            events.ctypes.data,
            log_n.ctypes.data,
            new_lib.candidate,
            new_lib.candidate,
            seat_lib.duck_action,
            seat_lib.brake_transfer,
            new_lib.task_r,
        )
        s_o = np.zeros(4096, dtype="<f8")
        s_n = np.zeros(4096, dtype="<f8")
        s_o[0] = s_n[0] = 1.0
        for t in range(ticks):
            obs = np.zeros(61, dtype="<f8")
            obs[1] = -0.5 + 0.1 * np.sin(t * 0.2)
            obs[3] = -0.25 if t < 40 else -0.05
            obs[4] = 0.02 * np.cos(t * 0.3)
            obs[5] = -0.88 if t < 40 else -0.99
            obs[6:20] = rng.uniform(-0.1, 0.1, 14)
            obs[20:34] = rng.uniform(-0.3, 0.3, 14)
            u_o = np.zeros(14, dtype="<f8")
            u_n = np.zeros(14, dtype="<f8")
            rc_o = orig_lib.trial(
                params.ctypes.data, s_o.ctypes.data, obs.ctypes.data, u_o.ctypes.data
            )
            rc_n = new_lib.trial(
                params.ctypes.data, s_n.ctypes.data, obs.ctypes.data, u_n.ctypes.data
            )
            assert rc_o == rc_n
            np.testing.assert_array_equal(u_o, u_n)
        np.testing.assert_array_equal(s_o, s_n)
        np.testing.assert_array_equal(log_o, log_n)
