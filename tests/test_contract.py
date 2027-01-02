import json
import unittest
from pathlib import Path

import numpy as np

from microduck.compat import bind_legacy_lab_paths
from microduck.paths import local_dir

bind_legacy_lab_paths()

from lab.policy import PROFILES, Adapter, Onnx, fixed, load_bundle  # noqa: E402
from lab.world import Case, World, dev_case  # noqa: E402


class ContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not (local_dir() / "model" / "policy.onnx").is_file():
            raise unittest.SkipTest(
                "Private local/model/policy.onnx not staged; set MICRODUCK_LOCAL_DIR to run."
            )
        cls.world = World(load_bundle())
        cls.net = Onnx()

    def test_legacy_replay(self):
        data = json.loads(Path(__file__).with_name("legacy_samples.json").read_bytes())
        for row in data["rows"]:
            with self.subTest(tick=row["tick"]):
                w = self.world
                w.reset(Case())
                w.d.qpos[:] = row["qpos"]
                w.d.qvel[:] = row["qvel"]
                w.d.xmat[1] = row["rotation"]
                a = Adapter(w.home, PROFILES["export"])
                a.raw = np.array(row["last"])
                obs = a.observe(
                    w.sense(), [0.2, 0.01, -0.04], [0.02, -0.01, 0.05, 0.03]
                )
                np.testing.assert_array_equal(obs, row["obs"])
                raw = self.net(obs)
                np.testing.assert_allclose(raw, row["raw"], atol=1e-5, rtol=0)
                np.testing.assert_allclose(a.map(raw), row["target"], atol=1e-5, rtol=0)

    def test_raw_feedback_and_filter(self):
        a = Adapter(np.zeros(14), PROFILES["ft_filtered"])
        np.testing.assert_allclose(a.map(np.ones(14)), 0.7)
        np.testing.assert_allclose(
            a.map(-np.ones(14)), [-0.28] * 5 + [0] * 4 + [-0.28] * 5, atol=1e-7
        )
        obs = a.observe(np.zeros(34), [1, 2, 3])
        np.testing.assert_array_equal(obs[34:48], -1)
        np.testing.assert_array_equal(obs[48:51], [1, 2, 3])
        for invalid in (np.ones(15), np.full(14, np.nan)):
            with self.assertRaises(ValueError):
                a.map(invalid)

    def test_reset_and_clock(self):
        w = self.world

        def run():
            w.reset(dev_case(12))
            a = Adapter(w.home, PROFILES["execution"])
            for _ in range(40):
                w.advance(a.map(self.net(a.observe(w.sense(), [0.2, 0, 0]))))
            self.assertAlmostEqual(w.d.time, 0.8)
            return w.d.qpos.copy()

        first = run()
        w.reset(Case())
        w.advance(w.home)
        np.testing.assert_array_equal(first, run())

    def test_friction_and_delay(self):
        w = self.world
        w.reset(Case(friction=0.7, lag=4))
        w.advance(w.home + 0.01)
        np.testing.assert_array_equal(w.goal, w.home)
        w.advance(w.home + 0.02)
        np.testing.assert_allclose(w.goal, w.home + 0.01)
        for _ in range(50):
            w.advance(w.home + fixed(None))
        touched = set()
        for c in w.d.contact:
            if w.floor in c.geom:
                self.assertAlmostEqual(c.friction[0], 0.7)
                touched.update(c.geom)
        self.assertTrue(set(w.feet) <= touched)
