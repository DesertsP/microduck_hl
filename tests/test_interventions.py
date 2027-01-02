import unittest
from unittest.mock import patch

import numpy as np

from microduck.compat import bind_legacy_lab_paths
from microduck.paths import local_dir

bind_legacy_lab_paths()

from experiment01 import payload  # noqa: E402
from experiment01.drive_engine import Bench  # noqa: E402
from experiment01.drives import cases, configure  # noqa: E402
from experiment01.simulator import END, Sim, inputs  # noqa: E402


class Interventions(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not (local_dir() / "model" / "policy.onnx").is_file():
            raise unittest.SkipTest(
                "Private local/model/policy.onnx not staged; set MICRODUCK_LOCAL_DIR to run."
            )

    def setUp(self):
        # Replay within the archived experiment window without changing the global clock.
        self.clock = self.enterContext(patch("experiment01.simulator.time"))
        self.clock.time.return_value = END - 60

    def test_weight_grid(self):
        s = Sim()
        for seed in (0, 120002):
            for key, spec in payload.cases().items():
                rec = payload.reset(s, seed, spec)
                self.assertAlmostEqual(rec["g"], 820.0, places=9)
                if key == "nominal":
                    origin = rec["com_mm"]
                if key == "leftMass+10":
                    self.assertGreater(rec["com_mm"][1] - origin[1], 1.4)
                if key == "headMass+20":
                    self.assertGreater(rec["com_mm"][2] - origin[2], 2.6)
                if key == "inertia":
                    np.testing.assert_allclose(rec["com_mm"], origin, atol=1e-10)
            after = payload.reset(s, seed, {})
            np.testing.assert_allclose(after["com_mm"], origin, atol=1e-10)

    def test_neutral(self):
        a, b = Sim(), Bench()
        for seed in (0, 171001, 171002, 171003):
            x, _ = inputs(seed)
            a.reset(seed, seed % 4)
            configure(b, seed, {}, len(x))
            u = a.run("onnx", x)
            v = b.run("onnx", x)
            np.testing.assert_array_equal(u, v)

    def test_offsets(self):
        s = Bench()
        x, _ = inputs(0, 100, 0.0, False)
        rows = []
        for name in ["nominal", "ankleMount+1", "ankleRead+1"]:
            configure(s, 0, cases()[name], len(x))
            rows.append(s.run("fixed", x))
        base, mech, enc = rows
        np.testing.assert_allclose(base[:, :7], enc[:, :7])
        np.testing.assert_allclose(mech[0, 16:50], enc[0, 16:50])
        self.assertGreater(abs(mech[:, :7] - base[: len(mech), :7]).max(), 0.001)
        np.testing.assert_allclose(
            mech[0, [68, 77]] - base[0, [68, 77]], np.deg2rad([1, -1])
        )
        configure(s, 0, cases()["ankleMount+3"], len(x))
        from experiment01.simulator import callback

        y = s.run(callback(lambda o: np.ones(14) * 10), x, early=True)
        self.assertTrue(y[0, 15] == 1)
        np.testing.assert_allclose(y[0, 78:92], s.c.high)

    def test_drive(self):
        s = Bench()
        x, _ = inputs(0, 240, 0.2, False)
        vals = {}
        for name in [
            "nominal",
            "LLegLag20",
            "LKneeWeak",
            "warm20",
            "lowSag",
            "lowSagFloor",
            "ankleMount-1",
        ]:
            h = configure(s, 0, cases()[name], len(x))
            y = s.run("onnx", x)
            vals[name] = (y, h[: len(y)])
        self.assertEqual(vals["lowSag"][1][:, 2].min(), 7.0)
        self.assertLess(vals["lowSagFloor"][1][:, 2].min(), 7.0)
        self.assertGreater(vals["warm20"][1][:, 4:18].max(), 0.001)
        for name, (y, _) in vals.items():
            if name != "nominal":
                self.assertFalse(np.array_equal(y, vals["nominal"][0]))
