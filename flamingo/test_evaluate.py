"""Boundary checks for the offline scorer and the archived evidence."""
import hashlib
import unittest
from types import SimpleNamespace

import numpy as np

from .evaluate import HERE, archive, pairs, score


class HoldTest(unittest.TestCase):
    def setUp(self):
        self.y = np.zeros((420, 96))
        self.y[:, 3] = 1
        self.y[:, 7:9] = 4
        self.q = np.zeros((1681, 11))
        self.q[:, 3] = 1
        self.samples = np.tile([4., 1., 0., 0.], (1680, 1))
        self.samples[300:700] = [8., 0., 0., 30.]
        self.model = SimpleNamespace(jnt_range=np.tile([-.4, .4], (5, 1)))

    def evaluate(self):
        return score(self.model, self.q, self.y, self.samples)

    def test_exact_threshold_and_band_edges(self):
        self.samples[300, 3], self.samples[699, 3] = 25, 35
        self.assertTrue(self.evaluate()["pass_30mm_2s"])
        self.samples[699, 3] = 35.01
        self.assertFalse(self.evaluate()["pass_30mm_2s"])

    def test_no_stitching(self):
        for sample in ([.2, 0, 0, 30], [8, 1, 0, 30], [8, 0, 1, 30], [8, 0, 0, 24]):
            self.samples[500] = sample
            self.assertFalse(self.evaluate()["pass_30mm_2s"])

    def test_return_and_faults(self):
        self.y[-1, 8] = 0
        self.assertFalse(self.evaluate()["pass_30mm_2s"])
        self.y[-1, 8] = 4
        for flag in (1, 2, 4, 8, 16):
            self.y[-1, 15] = flag
            self.assertFalse(self.evaluate()["pass_30mm_2s"])


class EvidenceTest(unittest.TestCase):
    def test_paired_results(self):
        rows = archive("v3")
        v2 = HERE / "v2" / "metrics.json"
        self.assertEqual(hashlib.sha256(v2.read_bytes()).hexdigest(), rows["hashes"]["metrics.json"])
        reused = dict(pairs("v3-previous"))
        self.assertEqual(len(reused), 32)
        for seed, old in pairs("v2-heldout"):
            self.assertEqual(reused[seed]["v2"]["sim_sha256"], old["v2"]["sim_sha256"])
        fresh = dict(pairs("v3-heldout"))
        self.assertEqual(set(fresh), set(range(8524420, 8524468)))
        self.assertTrue(set(fresh).isdisjoint(reused))
        for group, passed, falls, added, lost, over in (
            ("previous", 31, 1, 1, 1, 1), ("heldout", 43, 5, 5, 4, 4)
        ):
            a = rows[group]
            self.assertEqual(sum(r["v3"]["pass_30mm_2s"] for r in a), passed)
            self.assertEqual(sum(bool(r["v3"]["flags"] & 2) for r in a), falls)
            self.assertEqual(sum(bool(r["v3"]["flags"] & 2) and not r["v2"]["flags"] & 2
                                 for r in a), added)
            self.assertEqual(sum(r["v2"]["short"] and not r["v3"]["short"] for r in a), lost)
            self.assertEqual(sum(r["v3"]["pass_30mm_2s"] and min(r["v3"]["left_hip_margin_deg"]) < 0
                                 for r in a), over)
