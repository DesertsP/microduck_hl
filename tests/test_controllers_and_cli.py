"""Tests for NativeController, unified CLI, service.py overlay, and sim visualization imports."""

from __future__ import annotations

import ctypes as ct
import importlib
import json
from pathlib import Path

import numpy as np
import pytest

from fusion_manual.brake_build import overlay as build_manual_overlay
from microduck.cli import main as cli_main
from microduck.compiler import compile_source, load_library
from microduck.controllers import NativeController, list_policies
from microduck.integrity import verify_fusion_freeze, verify_g37_gains, verify_night01_policy
from microduck.paths import (
    FUSION_MANUAL_ROOT,
    NIGHT01_POLICY_ROOT,
    REAL_ROOT,
    local_dir,
    q12_walk_source,
)
from sim import native as sim_native


def test_native_controller_step_and_reset() -> None:
    meta = verify_night01_policy()
    ctrl = NativeController.from_source(
        NIGHT01_POLICY_ROOT / "controller.c",
        NIGHT01_POLICY_ROOT / "constants.bin",
        expected_doubles=meta["doubles"],
    )
    obs = np.zeros(61, dtype=np.float64)
    obs[5] = -1.0  # upright gravity vector

    ctrl.reset()
    rc1, u1 = ctrl.step(obs)
    assert rc1 == 0
    assert u1.shape == (14,)
    assert np.isfinite(u1).all()

    # Determinism after reset
    ctrl.reset()
    rc2, u2 = ctrl.step(obs)
    assert rc2 == rc1
    np.testing.assert_array_equal(u1, u2)

    with pytest.raises(ValueError):
        ctrl.step(np.zeros(10, dtype=np.float64))


def test_cli_subcommands(capsys: pytest.CaptureFixture[str]) -> None:
    assert cli_main(["verify", "--full"]) == 0
    out = capsys.readouterr().out
    assert "policies/night01_main" in out
    assert "night01 core freeze" in out

    assert cli_main(["policies"]) == 0
    pol_out = capsys.readouterr().out
    for entry in list_policies():
        assert entry.id in pol_out

    assert cli_main(["audit-links"]) == 0
    assert "resolved cleanly" in capsys.readouterr().out
    assert cli_main(["audit-repo", "--json"]) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["active_sys_path_hacks"] == []
    assert report["broken_active_links"] == []


def test_sim_native_legacy_reexports_and_visual_module_imports() -> None:
    assert hasattr(sim_native, "platform")
    assert hasattr(sim_native, "mj")
    for mod_name in ("sim.gallery", "sim.preview", "sim.montage"):
        mod = importlib.import_module(mod_name)
        assert mod is not None


def test_supervised_rise_lease_overlay_and_service_build_patch_anchor() -> None:
    """Verify service.py's C11 supervised m03 mode compiles cleanly and its build.rs patch anchor matches."""
    walk, _, _ = verify_fusion_freeze()
    gains = np.array(verify_g37_gains(), dtype="<f8")
    params = np.fromfile(NIGHT01_POLICY_ROOT / "constants.bin", dtype="<f8")

    # Compile MD_ENABLE_RISE_BRAKE=1 + MD_SUPERVISED_RISE_LEASE=1 via TinyCC/Zig
    sup_src = walk + b"\n" + build_manual_overlay(enable_brake=True, supervised_lease=True).encode("utf-8")
    lib = load_library(compile_source("test_supervised_m03", sup_src))
    lib.duck_check.argtypes = [ct.c_void_p, ct.c_int]
    assert lib.duck_check(params.ctypes.data, params.size) == 1
    lib.tune.argtypes = [ct.c_void_p]
    lib.tune(gains.ctypes.data)
    assert hasattr(lib, "manual_step")

    # Verify the exact build.rs patch anchors in fusion_manual/service.py match real/runtime69
    build_rs = (REAL_ROOT / "runtime69" / "additions" / "duck-control" / "build.rs").read_text("utf-8")
    assert build_rs.count('    let obj = out.join("walk.o");') == 1
    assert build_rs.count('                "-Dcontrol=md_walk_step",') == 1
    assert build_rs.count("            .arg(obj)") == 1


def test_fusion_manual_closed_loop_rise_and_seat_match_archive() -> None:
    """Closed-loop MuJoCo parity against archived fusion_manual/results.json when private assets exist."""
    if not (local_dir() / "model" / "policy.onnx").is_file() or not q12_walk_source().is_file():
        pytest.skip("Private local ONNX or Q12 source not staged")

    from fusion_manual import run as fm_run

    fm_run.load()
    rows = json.loads((FUSION_MANUAL_ROOT / "results.json").read_bytes())
    for task in ("rise", "seat", "stop"):
        expected = next(r for r in rows if r["job"][0] == task)
        got = fm_run.run(expected["job"])
        assert got == expected, f"Closed-loop regression mismatch on fusion_manual task={task}"


def test_sim_module_path_hygiene() -> None:
    assert Path(sim_native.PKG).is_dir()
    assert Path(sim_native.TRIAL).is_dir()
