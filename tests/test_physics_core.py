"""Tests for the unified ``microduck.physics`` and ``microduck.eval`` layers (zero private assets)."""

from __future__ import annotations

import subprocess
import sys

import numpy as np
import pytest

from microduck.eval.metrics import (
    count_gait_alternations,
    extract_tilt_yaw,
    p95_mm,
    summarize_paired_deltas,
)
from microduck.physics import (
    PROFILES,
    FixedPolicy,
    MicroduckWorld,
    ObservationAdapter,
    SimCase,
    dev_case,
)


def test_physics_layer_does_not_import_onnxruntime() -> None:
    proc = subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys, microduck.physics; assert 'onnxruntime' not in sys.modules",
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    assert proc.returncode == 0


def test_observation_adapter_scaling_and_lowpass() -> None:
    adapter = ObservationAdapter(np.zeros(14), PROFILES["ft_filtered"])
    np.testing.assert_allclose(adapter.map(np.ones(14)), 0.7)
    np.testing.assert_allclose(
        adapter.map(-np.ones(14)),
        [-0.28] * 5 + [0.0] * 4 + [-0.28] * 5,
        atol=1e-7,
    )
    obs = adapter.observe(np.zeros(34), [1.0, 2.0, 3.0])
    assert obs.shape == (61,)
    np.testing.assert_array_equal(obs[34:48], -1.0)
    np.testing.assert_array_equal(obs[48:51], [1.0, 2.0, 3.0])
    for invalid in (np.ones(15), np.full(14, np.nan)):
        with pytest.raises(ValueError):
            adapter.map(invalid)


def test_microduck_world_determinism_and_contacts() -> None:
    world = MicroduckWorld()
    policy = FixedPolicy()

    def run_short() -> np.ndarray:
        world.reset(dev_case(1910))
        adapter = ObservationAdapter(world.home, PROFILES["execution"])
        for _ in range(25):
            obs = adapter.observe(world.sense(), [0.0, 0.0, 0.0])
            world.advance(adapter.map(policy(obs)))
        return world.d.qpos.copy()

    first = run_short()
    world.reset(SimCase(friction=0.7, lag=4))
    for _ in range(30):
        world.advance(world.home)
    forces = world.foot_normal_forces()
    assert forces.shape == (2,)
    assert np.all(forces > 0.0)
    np.testing.assert_array_equal(first, run_short())


def test_eval_metrics_helpers() -> None:
    qpos = np.array([[0.0, 0.0, 0.12, 1.0, 0.0, 0.0, 0.0]])
    tilt, yaw = extract_tilt_yaw(qpos)
    np.testing.assert_allclose(tilt, [0.0], atol=1e-12)
    np.testing.assert_allclose(yaw, [0.0], atol=1e-12)

    assert count_gait_alternations([2, 2, 0, 0, 2, 2], [0, 0, 2, 2, 0, 0]) == 2
    assert p95_mm([0.01, 0.02, 0.03, 0.04, 0.05]) == 48.0
    summary = summarize_paired_deltas([1.0, 2.0, 3.0], [1.5, 2.0, 2.5])
    assert summary == {"n": 3, "median_delta": 0.0, "candidate_lower": 1, "baseline_lower": 1}
