import unittest

from microduck.eval.inference import interval, paired_bootstrap, pairs


class Bounds(unittest.TestCase):
    def test_exact(self):
        self.assertAlmostEqual(interval(0, 20)[1], 0.16843347098)
        self.assertAlmostEqual(interval(10, 20)[0], 0.27195784956)
        self.assertAlmostEqual(interval(10, 20)[1], 0.72804215044)
        self.assertEqual(interval(1024, 1024)[1], 1)

    def test_comparison(self):
        a = [
            {
                "seed": i,
                "family": i % 4,
                "vx": 0.2,
                "task": "short",
                "success": True,
                "ticks": 350,
                "dx": 0.5,
                "dy": 0.03,
                "yaw": -0.6,
                "stop": 0.02,
                "tilt": 4,
            }
            for i in range(40)
        ]
        b = [dict(r, success=bool(i % 2), stop=0.03) for i, r in enumerate(a)]
        self.assertEqual(pairs(a, b)["code_only"], 20)
        self.assertAlmostEqual(paired_bootstrap(a, b, 200)["stop"]["ci95"][1], -0.01)
        self.assertEqual(paired_bootstrap(a, b, 200, strict=True)["n"], 20)
        with self.assertRaises(ValueError):
            pairs(a, b[:-1])
