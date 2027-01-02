"""Read-only regression checks for the published offline study. No robot or ONNX required."""

import csv
import hashlib
import json
import unittest
from pathlib import Path

from research.advance.paired_recovery import read_trials, summarize, timing

ROOT = Path(__file__).resolve().parents[1] / "research" / "advance"


class AdvanceArchive(unittest.TestCase):
    def test_frozen_evidence(self):
        manifest = json.loads((ROOT / "results/hashes.json").read_bytes())
        self.assertIn("frozen/controller.c", manifest)
        for name, digest in manifest.items():
            with self.subTest(name=name), (ROOT / name).open("rb") as data:
                self.assertEqual(
                    hashlib.file_digest(data, "sha256").hexdigest(), digest
                )

    def test_gate_does_not_pool_strengths(self):
        full = json.loads((ROOT / "results/totals.json").read_bytes())["full"]
        levels = {k: v for k, v in full.items() if k.startswith("level/")}
        self.assertEqual(len(levels), 9)
        self.assertEqual({row["n"] for row in levels.values()}, {3024})
        self.assertEqual(
            {
                k
                for k, v in levels.items()
                if v["test"]["falls"] > v["execution"]["falls"]
            },
            {"level/0.14", "level/0.24"},
        )
        for actor, total in (("base", 14139), ("test", 6602), ("execution", 8106)):
            self.assertEqual(sum(v[actor]["falls"] for v in levels.values()), total)
            self.assertEqual(full["motion"][actor]["falls"], total)

    def test_paired_latency_excludes_missing_events(self):
        delta = timing(
            [
                ({"fall": 20, "stable": 100}, {"fall": 30, "stable": 90}),
                ({"fall": 40, "stable": 90}, {"fall": 45, "stable": -1}),
            ]
        )
        self.assertEqual((delta["eligible"], delta["observed"]), (2, 1))
        self.assertEqual(delta["median_candidate_minus_rl_ms"], 400)
        self.assertIsNone(timing([])["median_candidate_minus_rl_ms"])

    def test_matched_recovery(self):
        report = summarize()
        self.assertEqual(report["live"], 1008)
        common = report["common"]
        self.assertEqual((common["eligible"], common["observed"]), (365, 364))
        self.assertEqual(common["rl_faster"], 346)
        self.assertEqual(common["median_candidate_minus_rl_ms"], 2470)
        self.assertEqual(report["relapse_without_service_confirmation"], 13)

    def test_stop_interruptions_are_visible(self):
        stops = [actors[1] for job, actors in read_trials() if job[-1] == "stop"]
        self.assertEqual(len(stops), 336)
        rising = [r for r in stops if 2 <= r["phase_at_5"] <= 5]
        self.assertEqual(len(rising), 148)
        self.assertTrue(all(r["blocked"] == 250 and r["reason"] == 2 for r in rising))
        self.assertFalse(any(r["stale_frames"] for r in stops))

    def test_published_tables_keep_progress_separate(self):
        for folder, metric in (
            ("extension", "survivor_progress"),
            ("reverse", "pre_progress"),
        ):
            with (ROOT / folder / "summary.csv").open(encoding="utf-8-sig") as f:
                rows = list(csv.DictReader(f))
            self.assertTrue(rows)
            self.assertNotIn("gain", rows[0])
            for candidate, rl in zip(rows[1::3], rows[2::3], strict=True):
                self.assertEqual(
                    (candidate["actor"], rl["actor"]), ("test", "execution")
                )
                if candidate["task"] != "motion":
                    self.assertTrue(candidate[metric])
                self.assertEqual(
                    int(candidate["success"]) - int(rl["success"]),
                    int(candidate["added_passes"]) - int(candidate["lost"]),
                )
