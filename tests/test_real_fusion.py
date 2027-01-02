"""Tests for ``real/fusion`` stdlib isolation, overlay anchors, Q09 paths, and field telemetry."""

from __future__ import annotations

import ctypes as ct
import json
import subprocess
import sys

import numpy as np
import pytest

from policies.supervisor.compose import compose_supervisor_overlay
from policies.verify import NIGHT01_DIR, REPO_ROOT, verify_fusion_freeze, verify_g37_gains
from real.fusion.field_compare import FIELD_FILES, compare_field_recordings, default_sysid_dir
from sim.compiler import compile_source, load_library
from sim.paths import BENCHMARKS_DIR, REAL_DIR


def test_real_fusion_modules_remain_pure_stdlib() -> None:
    """``real/fusion/`` must never depend on ``sim``, ``numpy``, or ``mujoco``."""
    code = (
        "import sys\n"
        "import real.fusion.build_overlay, real.fusion.field_compare\n"
        "bad = [m for m in ('sim', 'numpy', 'mujoco', 'onnxruntime') if m in sys.modules]\n"
        "assert not bad, f'Unexpected dependency in real/fusion: {bad}'\n"
    )
    subprocess.run([sys.executable, "-c", code], cwd=REPO_ROOT, check=True)


def test_supervised_m03_overlay_compiles_and_build_rs_anchors_match() -> None:
    walk, _, _ = verify_fusion_freeze()
    gains = np.array(verify_g37_gains(), dtype="<f8")
    params = np.fromfile(NIGHT01_DIR / "constants.bin", dtype="<f8")

    sup_src = (
        walk
        + b"\n"
        + compose_supervisor_overlay(enable_rise_damping=True, supervised_lease=True).encode(
            "utf-8"
        )
    )
    lib = load_library(compile_source("test_supervised_m03", sup_src))
    lib.duck_check.argtypes = [ct.c_void_p, ct.c_int]
    assert lib.duck_check(params.ctypes.data, params.size) == 1
    lib.tune.argtypes = [ct.c_void_p]
    lib.tune(gains.ctypes.data)
    assert hasattr(lib, "manual_step")

    build_rs = (REAL_DIR / "runtime69" / "additions" / "duck-control" / "build.rs").read_text(
        "utf-8"
    )
    assert build_rs.count('    let obj = out.join("walk.o");') == 1
    assert build_rs.count('                "-Dcontrol=md_walk_step",') == 1
    assert build_rs.count("            .arg(obj)") == 1


def test_q09_offline_build_paths_resolve_cleanly() -> None:
    q09 = REAL_DIR / "q09"
    assert (q09 / "build.py").is_file()
    assert (q09 / "service" / "adapt.py").is_file()
    assert (q09.parent / "runtime69" / "restore.py").is_file()
    assert (q09.parent / "runtime69" / "runtime-pins.json").is_file()
    assert (q09.parents[1] / "policies" / "night01_main" / "controller.c").is_file()


def test_field_telemetry_matches_archived_summary() -> None:
    sdir = default_sysid_dir()
    if not all((sdir / rel).is_file() for rel in FIELD_FILES.values()):
        pytest.skip("Local m02/m03 sysid recordings not present")
    expected = json.loads((BENCHMARKS_DIR / "fusion_field_m02_m03.json").read_bytes())
    assert compare_field_recordings(root=sdir) == expected

    proc = subprocess.run(
        [
            sys.executable,
            "-I",
            "-B",
            "-S",
            str(REAL_DIR / "fusion" / "field_compare.py"),
            "--sysid-dir",
            str(sdir),
            "--check",
        ],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    assert "[ok]" in proc.stdout
