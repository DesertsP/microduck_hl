"""Unified C-engine rollout parity, determinism, scoring, and impulse tests."""

from __future__ import annotations

import numpy as np
import pytest

from microduck.controllers import NativeController
from microduck.eval.scoring import assess, sliding, support
from microduck.integrity import verify_night01_policy
from microduck.paths import NIGHT01_POLICY_ROOT, local_dir
from microduck.physics import PROFILES, MicroduckWorld, ObservationAdapter, OnnxPolicy, SimCase
from microduck.sim_engine.core import Sim, callback, inputs


@pytest.fixture(scope="module")
def sim_engine() -> Sim:
    return Sim()


def test_c_engine_matches_python_world_on_code_policy(sim_engine: Sim) -> None:
    """Verify ``csrc/engine/engine.c`` matches ``MicroduckWorld`` frame-by-frame for 80 ticks."""
    meta = verify_night01_policy()
    ctrl = NativeController.from_source(
        NIGHT01_POLICY_ROOT / "controller.c",
        NIGHT01_POLICY_ROOT / "constants.bin",
        expected_doubles=meta["doubles"],
    )
    x, _ = inputs(0, noise=False)
    sim_engine.reset()
    y = sim_engine.run(ctrl.lib.control, x[:80], ctrl.params)

    world = MicroduckWorld()
    world.reset(SimCase())
    adapter = ObservationAdapter(world.home, PROFILES["export"])
    ctrl.reset()
    for i in range(80):
        obs = adapter.observe(world.sense(), x[i, :3])
        rc, raw = ctrl.step(obs)
        assert rc == 0
        u = adapter.map(raw)
        world.advance(u)
        np.testing.assert_allclose(y[i, 16:50], obs[:34], rtol=0, atol=1e-5)
        np.testing.assert_allclose(y[i, 64:78], u, rtol=0, atol=1e-5)
        np.testing.assert_allclose(y[i, :7], world.d.qpos[:7], rtol=0, atol=1e-5)


@pytest.mark.skipif(
    not (local_dir() / "model" / "policy.onnx").is_file(),
    reason="Private local/model/policy.onnx not staged",
)
def test_c_engine_matches_python_world_on_onnx(sim_engine: Sim) -> None:
    x, _ = inputs(0, noise=False)
    net = OnnxPolicy()
    sim_engine.reset()
    y = sim_engine.run(callback(net), x[:80], None)

    world = MicroduckWorld()
    world.reset(SimCase())
    adapter = ObservationAdapter(world.home, PROFILES["export"])
    for i in range(80):
        obs = adapter.observe(world.sense(), x[i, :3])
        u = adapter.map(net(obs))
        world.advance(u)
        np.testing.assert_allclose(y[i, 16:50], obs[:34], rtol=0, atol=1e-5)
        np.testing.assert_allclose(y[i, 64:78], u, rtol=0, atol=1e-5)
        np.testing.assert_allclose(y[i, :7], world.d.qpos[:7], rtol=0, atol=1e-5)


def test_c_engine_reset_determinism(sim_engine: Sim) -> None:
    meta = verify_night01_policy()
    ctrl = NativeController.from_source(
        NIGHT01_POLICY_ROOT / "controller.c",
        NIGHT01_POLICY_ROOT / "constants.bin",
        expected_doubles=meta["doubles"],
    )
    fixed_cb = callback(lambda _obs: np.zeros(14, dtype=np.float32))
    x, _ = inputs(70)
    sim_engine.reset(70, 1)
    y1 = sim_engine.run(ctrl.lib.control, x[:120], ctrl.params)
    sim_engine.reset(123, 3, alt=True)
    sim_engine.run(fixed_cb, x[:80], None)
    sim_engine.reset(70, 1)
    y2 = sim_engine.run(ctrl.lib.control, x[:120], ctrl.params)
    np.testing.assert_array_equal(y1, y2)
    assert not np.any(y1[:, 15].astype(int) & 8)


def test_scoring_and_impulse_response(sim_engine: Sim) -> None:
    fixed_cb = callback(lambda _obs: np.zeros(14, dtype=np.float32))
    sim_engine.reset()
    x, _ = inputs(0, noise=False)
    y = sim_engine.run(fixed_cb, x, None)
    assert not assess(y)["success"]
    assert not np.any(support(y))
    y[:, 11] = 0.001
    assert sliding(y) > 0.3
    y[::5, 7] = 0
    assert sliding(y) < 0.005

    x_stand, _ = inputs(552, "stand")
    assert np.linalg.norm(x_stand[:, 7:9], axis=1).sum() * 0.02 == pytest.approx(0.09 * 60)
    sim_engine.reset()
    a = sim_engine.run(fixed_cb, x_stand[:500], None)
    x_stand[:, 7:9] = 0
    sim_engine.reset()
    b = sim_engine.run(fixed_cb, x_stand[:500], None)
    np.testing.assert_array_equal(a[:250], b[:250])
    assert abs(a[255, :3] - b[255, :3]).max() > 0.0001
