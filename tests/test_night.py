import unittest
from unittest.mock import patch

import numpy as np

from microduck.compat import bind_legacy_lab_paths
from microduck.paths import local_dir

bind_legacy_lab_paths()

from experiment01.score import assess, sliding, support  # noqa: E402
from experiment01.simulator import END, Sim, inputs  # noqa: E402
from lab.policy import PROFILES, Adapter, Onnx, load_bundle  # noqa: E402
from lab.world import Case, World  # noqa: E402


class NightTests(unittest.TestCase):
    def setUp(self):
        # Replay within the archived experiment window without changing the global clock.
        self.clock = self.enterContext(patch("experiment01.simulator.time"))
        self.clock.time.return_value = END - 60

    def test_expired_experiment_blocks_rollout(self):
        self.sim.reset()
        x, _ = inputs(0, noise=False)
        self.clock.time.return_value = END
        with self.assertRaises(TimeoutError):
            self.sim.run("fixed", x)

    @classmethod
    def setUpClass(cls):
        if not (local_dir() / "model" / "policy.onnx").is_file():
            raise unittest.SkipTest(
                "Private local/model/policy.onnx not staged; set MICRODUCK_LOCAL_DIR to run."
            )
        cls.sim = Sim()

    def test_match(self):
        s = self.sim
        s.reset()
        x, _ = inputs(0, noise=False)
        y = s.run("onnx", x)
        w = World(load_bundle())
        w.reset(Case())
        f = Onnx()
        a = Adapter(w.home, PROFILES["export"])
        for i in range(80):
            obs = a.observe(w.sense(), x[i, :3])
            u = a.map(f(obs))
            w.advance(u)
            np.testing.assert_allclose(y[i, 16:50], obs[:34], rtol=0, atol=1e-5)
            np.testing.assert_allclose(y[i, 64:78], u, rtol=0, atol=1e-5)
            np.testing.assert_allclose(y[i, :7], w.d.qpos[:7], rtol=0, atol=1e-5)

    def test_reset(self):
        s = self.sim
        x, _ = inputs(70)
        s.reset(70, 1)
        y = s.run("onnx", x)
        s.reset(123, 3, alt=True)
        s.run("fixed", x)
        s.reset(70, 1)
        np.testing.assert_equal(y, s.run("onnx", x))
        self.assertFalse(np.any(y[:, 15].astype(int) & 8))

    def test_control(self):
        self.sim.reset()
        x, _ = inputs(0, noise=False)
        y = self.sim.run("fixed", x)
        self.assertFalse(assess(y)["success"])
        self.assertFalse(np.any(support(y)))
        y[:, 11] = 0.001
        self.assertGreater(sliding(y), 0.3)
        y[::5, 7] = 0
        self.assertLess(sliding(y), 0.005)

    def test_impulse(self):
        x, _ = inputs(552, "stand")
        self.assertAlmostEqual(
            np.linalg.norm(x[:, 7:9], axis=1).sum() * 0.02, 0.09 * 60
        )
        self.sim.reset()
        a = self.sim.run("fixed", x[:500])
        x[:, 7:9] = 0
        self.sim.reset()
        b = self.sim.run("fixed", x[:500])
        np.testing.assert_equal(a[:250], b[:250])
        self.assertGreater(abs(a[255, :3] - b[255, :3]).max(), 0.0001)
