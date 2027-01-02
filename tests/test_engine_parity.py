"""C rollout engine vs Python MicroduckWorld parity, determinism, and impulse tests."""

from __future__ import annotations

import numpy as np
import pytest

from policies.verify import FUSION_V1_DIR, verify_fusion_freeze
from sim.compiler import CPolicy, compile_source
from sim.physics import (
    PROFILE_UNFILTERED,
    MicroduckWorld,
    ObservationAdapter,
    OnnxPolicy,
    SimCase,
)
from sim.rollouts.walk import Sim, callback, inputs
from sim.scoring import assess, sliding, support
from tests.conftest import has_local_onnx


@pytest.fixture(scope="module")
def walk_sim() -> Sim:
    return Sim()


@pytest.fixture(scope="module")
def fusion_cpolicy() -> CPolicy:
    walk, _, _ = verify_fusion_freeze()
    params = np.fromfile(FUSION_V1_DIR / "constants.bin", dtype="<f8")
    return CPolicy(compile_source("fusion_walk_parity", walk), params)


def test_c_engine_matches_python_world_on_fusion_policy(
    walk_sim: Sim,
    fusion_cpolicy: CPolicy,
) -> None:
    """Verify ``sim/engine/engine.c`` matches ``MicroduckWorld`` frame-by-frame for 80 ticks."""
    x, _ = inputs(0, noise=False)
    walk_sim.reset()
    y = walk_sim.run(fusion_cpolicy.lib.control, x[:80], fusion_cpolicy.params)

    world = MicroduckWorld()
    world.reset(SimCase())
    adapter = ObservationAdapter(world.home, PROFILE_UNFILTERED)
    fusion_cpolicy.reset()
    for i in range(80):
        obs = adapter.observe(world.sense(), x[i, :3])
        rc, raw = fusion_cpolicy.step(obs)
        assert rc == 0
        u = adapter.map(raw)
        world.advance(u)
        np.testing.assert_allclose(y[i, 16:50], obs[:34], rtol=0, atol=1e-5)
        np.testing.assert_allclose(y[i, 64:78], u, rtol=0, atol=1e-5)
        np.testing.assert_allclose(y[i, :7], world.d.qpos[:7], rtol=0, atol=1e-5)


@pytest.mark.skipif(not has_local_onnx(), reason="Private local/model/policy.onnx not staged")
def test_c_engine_matches_python_world_on_onnx(walk_sim: Sim) -> None:
    x, _ = inputs(0, noise=False)
    net = OnnxPolicy()
    walk_sim.reset()
    y = walk_sim.run(callback(net), x[:80], None)

    world = MicroduckWorld()
    world.reset(SimCase())
    adapter = ObservationAdapter(world.home, PROFILE_UNFILTERED)
    for i in range(80):
        obs = adapter.observe(world.sense(), x[i, :3])
        u = adapter.map(net(obs))
        world.advance(u)
        np.testing.assert_allclose(y[i, 16:50], obs[:34], rtol=0, atol=1e-5)
        np.testing.assert_allclose(y[i, 64:78], u, rtol=0, atol=1e-5)
        np.testing.assert_allclose(y[i, :7], world.d.qpos[:7], rtol=0, atol=1e-5)


def test_c_engine_reset_determinism(walk_sim: Sim, fusion_cpolicy: CPolicy) -> None:
    fixed_cb = callback(lambda _obs: np.zeros(14, dtype=np.float32))
    x, _ = inputs(70)
    walk_sim.reset(70, 1)
    y1 = walk_sim.run(fusion_cpolicy.lib.control, x[:120], fusion_cpolicy.params)
    walk_sim.reset(123, 3, alt=True)
    walk_sim.run(fixed_cb, x[:80], None)
    walk_sim.reset(70, 1)
    y2 = walk_sim.run(fusion_cpolicy.lib.control, x[:120], fusion_cpolicy.params)
    np.testing.assert_array_equal(y1, y2)
    assert not np.any(y1[:, 15].astype(int) & 8)


def test_scoring_and_impulse_response(walk_sim: Sim) -> None:
    fixed_cb = callback(lambda _obs: np.zeros(14, dtype=np.float32))
    walk_sim.reset()
    x, _ = inputs(0, noise=False)
    y = walk_sim.run(fixed_cb, x, None)
    assert not assess(y)["success"]
    assert not np.any(support(y))
    y[:, 11] = 0.001
    assert sliding(y) > 0.3
    y[::5, 7] = 0
    assert sliding(y) < 0.005

    x_stand, _ = inputs(552, "stand")
    assert np.linalg.norm(x_stand[:, 7:9], axis=1).sum() * 0.02 == pytest.approx(0.09 * 60)
    walk_sim.reset()
    a = walk_sim.run(fixed_cb, x_stand[:500], None)
    x_stand[:, 7:9] = 0
    walk_sim.reset()
    b = walk_sim.run(fixed_cb, x_stand[:500], None)
    np.testing.assert_array_equal(a[:250], b[:250])
    assert abs(a[255, :3] - b[255, :3]).max() > 0.0001
