"""Deduplicated tests for ``sim.physics`` contract, adapter, M6 world, and ONNX replay."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from policies.verify import REPO_ROOT
from sim.physics import (
    ACT_DIM,
    OBS_DIM,
    PROFILE_EMA_FILTERED,
    PROFILE_UNFILTERED,
    PROFILES,
    FixedPolicy,
    MicroduckWorld,
    ObservationAdapter,
    OnnxPolicy,
    SimCase,
    dev_case,
)
from tests.conftest import has_local_onnx

FIXTURE_PATH = Path(__file__).parent / "fixtures" / "velstand_onnx_samples.json"


def test_physics_layer_does_not_import_onnxruntime() -> None:
    code = (
        "import sys; import sim.physics; "
        "assert 'onnxruntime' not in sys.modules, 'onnxruntime leaked into sim.physics'"
    )
    subprocess.run([sys.executable, "-c", code], cwd=REPO_ROOT, check=True)


def test_observation_adapter_scaling_lowpass_and_validation() -> None:
    assert PROFILES["export"] == PROFILE_UNFILTERED
    assert PROFILES["execution"] == PROFILE_EMA_FILTERED

    adapter = ObservationAdapter(np.zeros(ACT_DIM), PROFILES["ft_filtered"])
    np.testing.assert_allclose(adapter.map(np.ones(ACT_DIM)), 0.7)
    np.testing.assert_allclose(
        adapter.map(-np.ones(ACT_DIM)),
        [-0.28] * 5 + [0.0] * 4 + [-0.28] * 5,
        atol=1e-7,
    )
    obs = adapter.observe(np.zeros(34), [1.0, 2.0, 3.0])
    assert obs.shape == (OBS_DIM,)
    np.testing.assert_array_equal(obs[34:48], -1.0)
    np.testing.assert_array_equal(obs[48:51], [1.0, 2.0, 3.0])
    for invalid in (np.ones(ACT_DIM + 1), np.full(ACT_DIM, np.nan)):
        with pytest.raises(ValueError):
            adapter.map(invalid)


def test_world_determinism_friction_and_delay() -> None:
    world = MicroduckWorld()
    fixed = FixedPolicy()

    world.reset(SimCase(friction=0.7, lag=4))
    world.advance(world.home + 0.01)
    np.testing.assert_array_equal(world.goal, world.home)
    world.advance(world.home + 0.02)
    np.testing.assert_allclose(world.goal, world.home + 0.01)

    for _ in range(50):
        world.advance(world.home + fixed(np.zeros(OBS_DIM)))
    touched: set[int] = set()
    for contact in world.d.contact:
        if world.floor in contact.geom:
            assert contact.friction[0] == pytest.approx(0.7)
            touched.update(int(g) for g in contact.geom)
    assert set(world.feet) <= touched
    assert world.foot_normal_forces().sum() > 5.0

    # Determinism check
    def run_dev() -> np.ndarray:
        world.reset(dev_case(42))
        adapter = ObservationAdapter(world.home, PROFILE_UNFILTERED)
        for _ in range(15):
            obs = adapter.observe(world.sense(), [0.0, 0.0, 0.0])
            world.advance(adapter.map(fixed(obs)))
        return world.d.qpos.copy()

    np.testing.assert_array_equal(run_dev(), run_dev())


@pytest.mark.skipif(not has_local_onnx(), reason="Private local/model/policy.onnx not staged")
def test_velstand_onnx_replay_samples() -> None:
    world = MicroduckWorld()
    net = OnnxPolicy()
    data = json.loads(FIXTURE_PATH.read_bytes())
    for row in data["rows"]:
        world.reset(SimCase())
        world.d.qpos[:] = row["qpos"]
        world.d.qvel[:] = row["qvel"]
        world.d.xmat[1] = row["rotation"]
        adapter = ObservationAdapter(world.home, PROFILE_UNFILTERED)
        adapter.raw = np.array(row["last"])
        obs = adapter.observe(
            world.sense(),
            [0.2, 0.01, -0.04],
            [0.02, -0.01, 0.05, 0.03],
        )
        np.testing.assert_array_equal(obs, row["obs"])
        raw = net(obs)
        np.testing.assert_allclose(raw, row["raw"], atol=1e-5, rtol=0)
        np.testing.assert_allclose(adapter.map(raw), row["target"], atol=1e-5, rtol=0)


@pytest.mark.skipif(not has_local_onnx(), reason="Private local/model/policy.onnx not staged")
def test_world_reset_and_clock_with_onnx() -> None:
    world = MicroduckWorld()
    net = OnnxPolicy()

    def rollout() -> np.ndarray:
        world.reset(dev_case(12))
        adapter = ObservationAdapter(world.home, PROFILE_EMA_FILTERED)
        for _ in range(40):
            world.advance(adapter.map(net(adapter.observe(world.sense(), [0.2, 0, 0]))))
        assert world.d.time == pytest.approx(0.8)
        return world.d.qpos.copy()

    first = rollout()
    world.reset(SimCase())
    world.advance(world.home)
    np.testing.assert_array_equal(first, rollout())
