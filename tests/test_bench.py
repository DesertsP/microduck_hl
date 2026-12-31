import unittest

import numpy as np

from lab.bench import END, START, STOP, matrix, score


class MetricsTests(unittest.TestCase):
    def test_static_not_walking(self):
        s = np.zeros((END, 7))
        row = score(s, "complete", 0, 0.2)
        self.assertIsNone(row["onset_s"])
        self.assertEqual(row["alternations"], 0)

    def test_start_stop_and_alternation(self):
        s = np.zeros((END, 7))
        s[START:, 0] = 0.04
        s[STOP:, 1] = 0.05
        s[START : START + 2, 5] = 5
        s[START + 3 : START + 5, 6] = 5
        row = score(s, "complete", 0, 0.2)
        self.assertEqual((row["dx_mm"], row["stop_excursion_mm"]), (40.0, 50.0))
        self.assertEqual(row["onset_s"], 0.02)
        self.assertEqual(row["alternations"], 1)

    def test_failure_not_dropped(self):
        row = score(np.zeros((4, 7)), "fall", 1, 0.2)
        self.assertEqual(row["ticks"], 4)
        self.assertIsNone(row["dx_mm"])

    def test_matrix(self):
        cases, profiles, commands = matrix("dev")
        self.assertEqual(len({c.seed for c in cases}), 16)
        self.assertEqual(matrix("dev"), (cases, profiles, commands))
