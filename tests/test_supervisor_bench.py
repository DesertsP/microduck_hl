"""Tests for terrain compliance, supervisor closed-loop bench, and damping benchmark schema."""

from __future__ import annotations

import gzip
import json

import pytest

from sim.paths import BENCHMARKS_DIR, q12_walk_source
from sim.rollouts.supervisor_bench import SupervisorBench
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


def test_supervisor_bench_closed_loop_matches_archive() -> None:
    """Closed-loop MuJoCo parity against ``benchmarks/fusion_supervisor_m02.json.gz``."""
    if not has_local_onnx() or not q12_walk_source().is_file():
        pytest.skip("Private local ONNX or Q12 source not staged")

    bench = SupervisorBench()
    with gzip.open(BENCHMARKS_DIR / "fusion_supervisor_m02.json.gz") as stream:
        rows = json.load(stream)
    for task in ("rise", "seat", "stop"):
        expected = next(r for r in rows if r["job"][0] == task)
        got = bench.run_job(expected["job"])
        assert got == expected, f"Closed-loop regression mismatch on SupervisorBench task={task}"
