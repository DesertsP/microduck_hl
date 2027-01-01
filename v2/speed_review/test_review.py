"""Read-only boundary, pairing and denominator checks, no physical rollouts."""
import csv
import unittest

from .report import HERE, phase


class Review(unittest.TestCase):
    def test_phases_use_zero_based_termination(self):
        for name, t in (("short14", 250), ("turnL", 310), ("stickR", 675)):
            row = dict(task=name, ticks=t, first10=t-2, fall=True)
            self.assertEqual(phase(row), "moving")
            row.update(ticks=t+1)
            self.assertEqual(phase(row), "stop_after10")
            row.update(first10=t)
            self.assertEqual(phase(row), "stop")
            row.update(fall=False)
            self.assertEqual(phase(row), "none")

    def test_pair_identities(self):
        for name in ("paired", "q09"):
            with (HERE / f"results/{name}.csv").open(encoding="utf8") as f:
                for row in csv.DictReader(f):
                    count = lambda k: int(row[k])
                    self.assertEqual(count("fall"), count("base_fall") + count("new_fall") - count("rescued"))
                    self.assertEqual(count("passed"), count("base_pass") + count("gained") - count("lost"))
                    self.assertEqual(count("fall"), count("moving_fall") + count("stop_fall") +
                                     count("before_move") + count("unclassified_fall"))
                    self.assertLessEqual(count("full_rescue"), count("rescued"))
                    self.assertLessEqual(count("speed_n"), count("n"))
                    self.assertLessEqual(count("stop_n"), count("n"))
                    if row["actor"] == "cap14" and row["task"] == "short14":
                        self.assertEqual(count("changed"), 0)

    def test_complete_grids(self):
        with (HERE / "results/movement.csv").open(encoding="utf8") as f:
            rows = [r for r in csv.DictReader(f) if r["kind"] != "all"]
        self.assertEqual(len(rows), 35)
        self.assertEqual(sum(int(r["n"]) for r in rows), 16800)
        self.assertTrue(all(int(r["n"]) == 480 for r in rows))


if __name__ == "__main__":
    unittest.main()
