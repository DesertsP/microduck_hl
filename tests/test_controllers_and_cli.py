"""Tests for NativeController, CLI, terrain/full-contact sim engine, Fusion overlay, and telemetry."""

from __future__ import annotations

import ctypes as ct
import importlib
import json
from pathlib import Path

import numpy as np
import pytest

from microduck.cli import main as cli_main
from microduck.compiler import compile_source, load_library
from microduck.controllers import NativeController, list_policies
from microduck.controllers.manual import ManualBench, compose_manual_overlay
from microduck.integrity import verify_fusion_freeze, verify_g37_gains, verify_night01_policy
from microduck.paths import (
    BENCHMARKS_ROOT,
    NIGHT01_POLICY_ROOT,
    REAL_ROOT,
    local_dir,
    q12_walk_source,
    sysid_dir,
)
from microduck.sim_engine.terrain import contact_profile, terrain_engine_source
from microduck.telemetry import FIELD_FILES, compare_field_recordings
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

    ctrl.reset()
    rc2, u2 = ctrl.step(obs)
    assert rc2 == rc1
    np.testing.assert_array_equal(u1, u2)

    with pytest.raises(ValueError):
        ctrl.step(np.zeros(10, dtype=np.float64))


def test_cli_subcommands(capsys: pytest.CaptureFixture[str]) -> None:
    assert cli_main(["verify"]) == 0
    out = capsys.readouterr().out
    assert "policies/night01_main" in out
    assert "policies/fusion_v1" in out

    assert cli_main(["policies"]) == 0
    pol_out = capsys.readouterr().out
    for entry in list_policies():
        assert entry.id in pol_out

    assert cli_main(["audit-links"]) == 0
    assert "resolved cleanly" in capsys.readouterr().out
    assert cli_main(["audit-repo", "--json"]) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["active_sys_path_hacks"] == []
    assert report["active_hardcoded_paths"] == []
    assert report["broken_active_links"] == []


def test_sim_native_reexports_and_visual_module_imports() -> None:
    assert hasattr(sim_native, "platform")
    assert hasattr(sim_native, "mj")
    for mod_name in ("sim.gallery", "sim.preview", "sim.montage"):
        mod = importlib.import_module(mod_name)
        assert mod is not None


def test_terrain_profile_and_engine_patch() -> None:
    wood = contact_profile("wood", 123)
    mat = contact_profile("mat", 123, strength=1.2)
    assert wood.shape == (12,)
    assert mat.shape == (12,)
    assert wood[0] == 0.0
    assert mat[0] == 1.0
    assert mat[3] > wood[3]  # larger compliance time constant on soft mat
    src = terrain_engine_source()
    assert "contact_patch(" in src
    assert "set_lab(" in src


def test_supervised_rise_lease_overlay_and_fusion_overlay_anchors() -> None:
    """Verify C11 supervised m03 mode compiles cleanly and ``real/fusion_overlay.py`` anchors match."""
    walk, _, _ = verify_fusion_freeze()
    gains = np.array(verify_g37_gains(), dtype="<f8")
    params = np.fromfile(NIGHT01_POLICY_ROOT / "constants.bin", dtype="<f8")

    sup_src = walk + b"\n" + compose_manual_overlay(enable_brake=True, supervised_lease=True).encode("utf-8")
    lib = load_library(compile_source("test_supervised_m03", sup_src))
    lib.duck_check.argtypes = [ct.c_void_p, ct.c_int]
    assert lib.duck_check(params.ctypes.data, params.size) == 1
    lib.tune.argtypes = [ct.c_void_p]
    lib.tune(gains.ctypes.data)
    assert hasattr(lib, "manual_step")

    build_rs = (REAL_ROOT / "runtime69" / "additions" / "duck-control" / "build.rs").read_text("utf-8")
    assert build_rs.count('    let obj = out.join("walk.o");') == 1
    assert build_rs.count('                "-Dcontrol=md_walk_step",') == 1
    assert build_rs.count("            .arg(obj)") == 1


def test_manual_bench_closed_loop_matches_archive() -> None:
    """Closed-loop MuJoCo parity against ``benchmarks/fusion_manual_results.json``."""
    if not (local_dir() / "model" / "policy.onnx").is_file() or not q12_walk_source().is_file():
        pytest.skip("Private local ONNX or Q12 source not staged")

    bench = ManualBench()
    rows = json.loads((BENCHMARKS_ROOT / "fusion_manual_results.json").read_bytes())
    for task in ("rise", "seat", "stop"):
        expected = next(r for r in rows if r["job"][0] == task)
        got = bench.run_job(expected["job"])
        assert got == expected, f"Closed-loop regression mismatch on ManualBench task={task}"


def test_field_telemetry_matches_archived_summary() -> None:
    """Verify m02/m03 real-robot sysid telemetry recomputation when local sysid archive exists."""
    sdir = sysid_dir()
    if not all((sdir / rel).is_file() for rel in FIELD_FILES.values()):
        pytest.skip("Local m02/m03 sysid recordings not present")
    expected = json.loads((BENCHMARKS_ROOT / "field_comparison.json").read_bytes())
    assert compare_field_recordings(root=sdir) == expected


def test_sim_module_path_hygiene() -> None:
    assert Path(sim_native.PKG).is_dir()
    assert Path(sim_native.ENGINE).is_file()
