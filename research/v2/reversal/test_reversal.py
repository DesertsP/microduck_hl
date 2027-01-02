"""Read-only checks of the stop diagnostics, paired counts and chart."""

import csv
from io import StringIO
import unittest

import numpy as np

from .compare import build
from .diagnose import HERE, detail, read, signed
from .plot import draw


class ReversalTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data, _ = read()
        cls.rows = [detail(*pair) for pair in cls.data.values()]

    def test_visibility_and_boundaries(self):
        t = np.array([249, 250, 269, 270, 271])
        sample = {"t": t, "p": np.array([12., 4., 4., -8., -2.])}
        a = signed(sample, "p", t != 250)
        self.assertEqual((a["front_t"], a["rear_t"], a["reverse"]), (269, 270, True))
        self.assertFalse(signed(sample, "p", t < 270)["reverse"])
        self.assertFalse(signed(sample, "p", t > 269)["reverse"])
        sample["p"][1:3] = [3.99, -8.]
        self.assertFalse(signed(sample, "p", t >= 249)["reverse"])

    def test_hold(self):
        held = [r for r in self.rows if r["hold"]]
        self.assertEqual(len(held), 96)
        self.assertEqual(sum(r["drops"] for r in held), 94)
        for r in held:
            self.assertEqual(r["stop_applied"], 251 if r["drops"] else None)
            self.assertEqual(r["drops"] == 0, r["pre_fall"])

    def test_timeline(self):
        for r in self.rows:
            self.assertEqual(r["pre_fall"] + r["stop_fall"], r["fall"])
            self.assertEqual(r["pre10_then_fall"] + r["late10_fall"], r["stop_fall"])
            if r["sensor_reverse"]:
                self.assertTrue(250 <= r["sensor_front_t"] < 270 <= r["sensor_rear_t"] < r["ticks"])
            if r["steady"]:
                self.assertFalse(r["fall"] or r["refused"])
                self.assertEqual(r["ticks"], 350)
            if r["late10_steady"]:
                self.assertFalse(r["success"])

    def test_totals(self):
        short = [r for r in self.rows if r["task"] == "short14"]
        self.assertEqual(len(short), 960)
        self.assertEqual(sum(r["success"] for r in short), 828)
        self.assertEqual(sum(r["late10_steady"] for r in short), 3)
        self.assertEqual(sum(r["sensor_reverse"] and r["fall"] for r in short), 29)
        self.assertEqual(sum(r["sensor_front"] and r["success"] for r in short), 139)
        self.assertEqual(sum(r["sensor_reverse"] and r["success"] for r in short), 0)
        self.assertEqual(sum(r["sensor_reverse"] and r["late10_fall"] for r in short), 27)

    def test_outputs(self):
        for filename, body in build().items():
            self.assertEqual(body, (HERE / "results" / filename).read_bytes(), filename)
            if filename != "paired_counts.csv":
                continue
            for row in csv.DictReader(StringIO(body.decode())):
                for metric in ("fall", "success", "sensor_reverse", "steady", "pre_fall", "stop_fall"):
                    self.assertEqual(int(row[metric]), int(row["old_"+metric]) +
                                     int(row["new_"+metric]) - int(row["removed_"+metric]))
        self.assertEqual(draw(self.data), (HERE / "reversal.svg").read_bytes())


if __name__ == "__main__":
    unittest.main()
