"""Read-only checks using the two development examples and in-memory metadata."""
from copy import deepcopy
import json
from pathlib import Path
import unittest

from .__main__ import status
from .inputs import archive, bundle, regression_grid
from .report import render
from .review import History, levels, link_freeze

HERE = Path(__file__).resolve().parent


class ArchiveAudit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = json.loads((HERE/"pre29_31/review.json").read_bytes())
        cls.a, cls.b = cls.data["sets"]

    def test_nomination_uses_same_program_and_four_sets(self):
        # A development-only fixture exercising the link. No holdout files.
        a = self.a
        f = dict(actor=a["actor"], source=a["controller"], knobs=a["knobs"], development=a["nomination"])
        self.assertEqual(link_freeze([a, self.b], f), "pre29_main")
        for key in ("main", "stresses", "forward", "regress"):
            wrong = deepcopy(f)
            wrong["development"][key]["sha256"] = "f"*64
            with self.assertRaises(ValueError):
                link_freeze([a], wrong)
        for field, v in (("actor", "another"), ("source", "f"*64), ("knobs", [0.]*12)):
            with self.assertRaises(ValueError):
                link_freeze([a], dict(f, **{field:v}))

    def test_threshold_rounding(self):
        for b, expected in [(71, [False, False, False]), (70, [True, False, False]),
                            (40, [True, True, False]), (10, [True, True, True])]:
            row = levels(dict(n=640, base_fall=100, fall=b))
            self.assertEqual(list(row["goals"].values()), expected)
        zero = levels(dict(n=640, base_fall=0, fall=0))
        self.assertEqual(list(zero["goals"].values()), [None]*3)

    def test_qualification_contrast(self):
        a, b = self.a, self.b
        self.assertTrue(a["protected"] and not a["mat"]["goals"]["30"])
        self.assertTrue(not b["protected"] and b["mat"]["goals"]["30"])
        self.assertEqual(b["repeated_q09"], 8368)
        self.assertEqual(b["panels"]["main"]["failed_surfaces"], ["splitR"])
        self.assertEqual(b["panels"]["main"]["surfaces"]["splitR"]["new_slide"], 1)
        self.assertEqual(b["panels"]["forward"]["failed_surfaces"], ["enter"])
        self.assertEqual(b["panels"]["forward"]["surfaces"]["enter"]["cross_lost"], 1)
        self.assertEqual(render(self.data), (HERE/"pre29_31/REPORT.md").read_bytes())

    def test_cli_distinguishes_veto_and_target(self):
        a, b = self.a, self.b
        self.assertEqual(status([a]), 0)
        self.assertEqual(status([a, b]), 1)
        self.assertEqual(status([b, dict(a, stage="frozen")]), 3)
        self.assertEqual(status([a, dict(b, stage="frozen")]), 1)
        self.assertEqual(status([a, dict(b, stage="frozen", protected=True)]), 0)

    def test_regression_schedule(self):
        self.assertEqual(len(list(regression_grid(9663000, 16))), 1632)
        self.assertEqual(len(list(regression_grid(9663000, 32))), 2984)

    def test_mixed_or_repeated(self):
        paths = archive("pre29")
        a = bundle(paths)
        with self.assertRaises(ValueError):
            bundle([*paths[:-1], archive("pre31")[-1]])
        with self.assertRaises(ValueError):
            bundle([paths[0]] * 4)
        history = History()
        history.register(a)
        with self.assertRaises(ValueError):
            history.register(a)
        a.key = (a.actor, "f"*64, a.key[2])
        with self.assertRaisesRegex(ValueError, "different C source"):
            history.register(a)

    def test_same_baseline(self):
        h = History()
        q = (9660000, "short14", "mat", "base")
        self.assertFalse(h.note(q, "code", {"trajectory":"1"*64}))
        self.assertTrue(h.note(q, "code", {"trajectory":"1"*64}))
        with self.assertRaises(ValueError):
            h.note(q, "code", {"trajectory":"2"*64})


if __name__ == "__main__":
    unittest.main()
