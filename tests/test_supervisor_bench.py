"""Tests for terrain compliance, pure-C & 4-actor SupervisorBench, and damping benchmarks."""

from __future__ import annotations

import gzip
import json
import os

import pytest

from sim.paths import BENCHMARKS_DIR, q12_walk_source
from sim.rollouts.supervisor_bench import PURE_C_ACTORS, SupervisorBench
from sim.rollouts.terrain import contact_profile, terrain_engine_source
from tests.conftest import has_local_onnx


def test_terrain_profile_and_engine_patch() -> None:
    wood = contact_profile("wood", 123)
    mat = contact_profile("mat", 123, strength=1.2)
    assert wood.shape == (12,)
    assert mat.shape == (12,)
    assert wood[0] == 0.0
    assert mat[0] == 1.0
    assert mat[3] > wood[3]
    src = terrain_engine_source()
    assert "contact_patch(" in src
    assert "set_lab(" in src


def test_rise_damping_benchmark_schema() -> None:
    with gzip.open(BENCHMARKS_DIR / "fusion_rise_damping_m03.json.gz") as stream:
        data = json.load(stream)
    assert len(data["rows"]) == 960
    groups = {row["group"] for row in data["rows"]}
    assert groups == {"dev", "hold", "stress", "stop"}
    assert set(data["rows"][0]["rows"]) == {"execution", "frozen", "m02", "m03"}


def test_pure_c_supervisor_bench_runs_without_private_assets() -> None:
    """Pure-C Fusion (frozen & m02) must match benchmark without ONNX/Q12 on any machine."""
    bench = SupervisorBench(with_onnx_baselines=False)
    with gzip.open(BENCHMARKS_DIR / "fusion_supervisor_m02.json.gz") as stream:
        rows = json.load(stream)
    for task in ("steady", "stop", "seat"):
        expected = next(r for r in rows if r["job"][0] == task)
        got = bench.run_pure_c_job(expected["job"])
        assert got["inputs"] == expected["inputs"]
        for actor in PURE_C_ACTORS:
            assert got["rows"][actor]["pass_case"] == expected["rows"][actor]["pass_case"]
            assert got["rows"][actor]["hard"] == expected["rows"][actor]["hard"]
            if os.name == "nt":
                assert got["rows"][actor] == expected["rows"][actor]


def test_supervisor_bench_full_four_actor_parity_with_private_assets() -> None:
    """Full 4-actor MuJoCo parity (ONNX + Q12 + frozen + m02) when private assets exist."""
    if not has_local_onnx() or not q12_walk_source().is_file():
        pytest.skip("Private local ONNX or Q12 source not staged")

    bench = SupervisorBench(with_onnx_baselines=True)
    with gzip.open(BENCHMARKS_DIR / "fusion_supervisor_m02.json.gz") as stream:
        rows = json.load(stream)
    for task in ("rise", "seat", "stop"):
        expected = next(r for r in rows if r["job"][0] == task)
        got = bench.run_job(expected["job"])
        assert got == expected, f"4-actor closed-loop mismatch on task={task}"
