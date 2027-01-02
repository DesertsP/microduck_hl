"""Development archives only. No controller rollouts or held-out outcomes."""

import csv
import gzip
from io import StringIO
import json
from types import SimpleNamespace
import unittest

from .__main__ import build
from .aggregate import Pair, DRAWS, Tables, transition, uncertainty
from .evidence import ROOT, SUITES, preflight, read_all, supplemental
from .report import stage


def parity(root):
    return {s: root / f"parity0{i+1}" for i, s in enumerate(SUITES)}


ARCHIVE = ROOT / "v2/evidence"


class Summary(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.suites, cls.meta = read_all(parity(ARCHIVE), "shadow", None)
        cls.files, cls.manifest = build(cls.suites, cls.meta)

    def table(self, name):
        data = self.files[name]
        if name.endswith(".gz"):
            data = gzip.decompress(data)
        return list(csv.DictReader(StringIO(data.decode())))

    def test_parity_and_references(self):
        for suite, total in zip(SUITES, (560, 1824, 432)):
            gates = self.manifest["gates"][suite]
            self.assertTrue(gates["protected_gates"])
            self.assertEqual(gates["counts"]["n"], total)
            self.assertEqual(gates["counts"]["changed"], 0)
        rows = self.table("groups.csv")
        main = {r["base"]: r for r in rows if r["suite"] == "main" and r["axis"] == "all"}
        self.assertEqual(set(main), {"code", "export", "execution"})
        self.assertEqual(main["export"]["protected"], "")
        self.assertEqual(main["execution"]["protected"], "")
        self.assertEqual(main["code"]["protected"], "0")
        self.assertEqual({k: v["base_pass"] for k, v in main.items()},
                         {"code": "382", "export": "3", "execution": "54"})
        for row in rows:
            self.assertEqual(int(row["base_fall"]) + int(row["new_fall"]) - int(row["rescued"]), int(row["fall"]))
            self.assertEqual(int(row["base_pass"]) + int(row["gained"]) - int(row["lost"]), int(row["passed"]))
            self.assertEqual(int(row["base_cross"]) + int(row["cross_gained"]) - int(row["cross_lost"]), int(row["cross"]))
            self.assertEqual(sum(int(v) for k, v in row.items() if k.startswith("class_")), int(row["transition_n"]))
            self.assertEqual(int(row["class_complete"]), int(row["cross"]))

    def test_graded_special_cases(self):
        cases = self.table("cases.csv.gz")
        self.assertEqual(len(cases), 3 * 560 + 1824 + 432)
        special = self.table("special.csv")
        self.assertEqual(len(special), 64)
        expected = {"long16": (28, 13, 7), "long20": (28, 16, 10)}
        for task, gold in expected.items():
            rows = [r for r in special if r["task"] == task]
            observed = len(rows), sum(int(r["success"]) for r in rows), sum(int(r["advanced30"]) for r in rows)
            self.assertEqual(gold, observed)
        self.assertEqual(sum(int(r["success"]) for r in special if r["task"] == "cycle"), 1)
        self.assertEqual(sum(int(r["success"]) for r in special if r["task"] == "stand"), 4)
        row = next(g["code"] for g in self.suites["forward"].values() if g["code"]["task"] == "long16")
        with self.assertRaisesRegex(ValueError, "30 cm"):
            supplemental(dict(row, advanced30=not row["advanced30"]))

    def test_raw_and_archive_agree_when_available(self):
        paths = parity(ROOT / "runs/v2")
        if not all((d / "complete.json").exists() for d in paths.values()):
            self.skipTest("local raw copies not available")
        suites, meta = read_all(paths, "shadow", None)
        self.assertEqual(meta, self.meta)
        self.assertEqual(suites, self.suites)

    def test_rejection_on_existing_nonzero_control(self):
        # Only check veto propagation on the existing development batch.
        suites, _ = read_all({"main": ARCHIVE / "speed02"}, "cap14", None)
        tables = Tables()
        tables.add("main", suites["main"], "cap14")
        gate = tables.gates["main"]
        self.assertFalse(gate["protected_gates"])
        self.assertEqual([gate["counts"][k] for k in ("new_fall", "new_hard", "protected")], [33, 41, 186])
        self.assertEqual(sum(r["protected"] for r in tables.cases), 186)
        self.assertEqual(sum(r["new_fall"] for r in tables.cases), 33)
        self.assertEqual(sum(bool(r["added_hard"]) for r in tables.cases), 41)

    def test_stages_and_design_guards(self):
        d = json.loads((ARCHIVE / "parity01/design.json").read_bytes())
        with self.assertRaisesRegex(ValueError, "incomplete"):
            preflight(dict(d, cases=d["cases"][1:]), "main", "shadow", None)
        with self.assertRaisesRegex(ValueError, "unknown candidate"):
            preflight(d, "main", "export", None)
        with self.assertRaisesRegex(ValueError, "expected frozen"):
            preflight(d, "main", "shadow", {"actor": "shadow"})
        self.assertEqual([stage(10, n) for n in (7, 4, 1)], ["达标", "优秀", "突破"])
        self.assertIn("零跌", stage(0, 0))

    def test_new_reason_is_not_masked(self):
        a = next(iter(self.suites["main"].values()))["code"]
        left = dict(a, success=False, hard=["support"])
        right = dict(a, success=False, hard=["support", "slide"])
        p = Pair(left, right)
        self.assertEqual(p.counts["new_hard"], 1)
        self.assertEqual(p.flags["hard", "slide", "added"], 1)
        self.assertEqual(p.flags["hard", "support", "added"], 0)
        self.assertEqual(transition(dict(a, kind="enter", ordered=False)), "not_ordered")

    def test_cluster_bootstrap_and_zero_denominators(self):
        def observation(seed, old, new):
            return SimpleNamespace(a={"seed": seed}, counts=dict(
                n=1, base_fall=old, fall=new, new_fall=int(new and not old), new_hard=int(new and not old),
                base_pass=1-old, passed=1-new))
        cases = [observation(1, 1, 0)] * 50 + [observation(2, 0, 1)] * 50
        out = uncertainty(cases)
        self.assertEqual((out["new_fall_pct_lo"], out["new_fall_pct_hi"]), (0, 100))
        self.assertGreater(out["positive_base_draws"], 0)
        self.assertLess(out["positive_base_draws"], DRAWS)
        out = uncertainty([observation(1, 0, 0), observation(2, 0, 0)])
        self.assertEqual((out["new_fall_pct_lo"], out["new_fall_pct_hi"]), (0, 0))
        self.assertIsNone(out["reduction_pct"])
        self.assertIsNone(out["reduction_pct_lo"])
        self.assertEqual(out["positive_base_draws"], 0)
        self.assertIsNone(uncertainty([observation(1, 0, 0)])["pass_diff_pp_hi"])


if __name__ == "__main__":
    unittest.main()
