"""Physics contract, adapter, delay/friction, and ONNX legacy replay tests."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from microduck.paths import local_dir
from microduck.physics import (
    PROFILES,
    FixedPolicy,
    MicroduckWorld,
    ObservationAdapter,
    OnnxPolicy,
    SimCase,
    dev_case,
)


def _has_local_onnx() -> bool:
    return (local_dir() / "model" / "policy.onnx").is_file()


def test_raw_feedback_and_filter() -> None:
    adapter = ObservationAdapter(np.zeros(14), PROFILES["ft_filtered"])
    np.testing.assert_allclose(adapter.map(np.ones(14)), 0.7)
    np.testing.assert_allclose(
        adapter.map(-np.ones(14)),
        [-0.28] * 5 + [0] * 4 + [-0.28] * 5,
        atol=1e-7,
    )
    obs = adapter.observe(np.zeros(34), [1, 2, 3])
    np.testing.assert_array_equal(obs[34:48], -1)
    np.testing.assert_array_equal(obs[48:51], [1, 2, 3])
    for invalid in (np.ones(15), np.full(14, np.nan)):
        with pytest.raises(ValueError):
            adapter.map(invalid)


def test_friction_and_delay() -> None:
    world = MicroduckWorld()
    fixed = FixedPolicy()
    world.reset(SimCase(friction=0.7, lag=4))
    world.advance(world.home + 0.01)
    np.testing.assert_array_equal(world.goal, world.home)
    world.advance(world.home + 0.02)
    np.testing.assert_allclose(world.goal, world.home + 0.01)
    for _ in range(50):
        world.advance(world.home + fixed(np.zeros(61)))
    touched: set[int] = set()
    for contact in world.d.contact:
        if world.floor in contact.geom:
            assert contact.friction[0] == pytest.approx(0.7)
            touched.update(int(g) for g in contact.geom)
    assert set(world.feet) <= touched


@pytest.mark.skipif(not _has_local_onnx(), reason="Private local/model/policy.onnx not staged")
def test_legacy_onnx_replay() -> None:
    world = MicroduckWorld()
    net = OnnxPolicy()
    data = json.loads(Path(__file__).with_name("legacy_samples.json").read_bytes())
    for row in data["rows"]:
        world.reset(SimCase())
        world.d.qpos[:] = row["qpos"]
        world.d.qvel[:] = row["qvel"]
        world.d.xmat[1] = row["rotation"]
        adapter = ObservationAdapter(world.home, PROFILES["export"])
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


@pytest.mark.skipif(not _has_local_onnx(), reason="Private local/model/policy.onnx not staged")
def test_reset_and_clock_with_onnx() -> None:
    world = MicroduckWorld()
    net = OnnxPolicy()

    def rollout() -> np.ndarray:
        world.reset(dev_case(12))
        adapter = ObservationAdapter(world.home, PROFILES["execution"])
        for _ in range(40):
            world.advance(adapter.map(net(adapter.observe(world.sense(), [0.2, 0, 0]))))
        assert world.d.time == pytest.approx(0.8)
        return world.d.qpos.copy()

    first = rollout()
    world.reset(SimCase())
    world.advance(world.home)
    np.testing.assert_array_equal(first, rollout())
