"""Synthetic integrity and no-offset tests for python -m terrain.gate."""
from copy import deepcopy
import gzip
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from .gate import audit, check


class GateTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)
        self.design = dict(batch="example", variants=dict(code=None, t01=[1.] * 12),
                           reference=False, source={"adaptive.c": "f"*64},
                           cases=[[9, "short14", "wood", "base"]])
        self.a = dict(seed=9, family=1, task="short14", kind="wood", stress="base",
                      lag=20, imu=0, surface=[0.0] * 12, ticks=350, steps=15, drops=0,
                      actor="code", trajectory="1"*64, trigger=0, success=True, fall=False,
                      errors=[], hard=[], advanced30=None, first10=None, tilt=4., slip_mm=2.,
                      stop_mm=20., onset=.6, vx_err=.02, vy_err=.03, turn_err=.1,
                      power_proxy=.15, jump=.23, peak_y=.04, yaw=-3., drift_mm=-5., dx=.51)
        self.b = dict(self.a, actor="t01")
        self.rows = [self.a, self.b]

    def save(self, compressed=False, path=None):
        p = path or self.path
        p.mkdir(exist_ok=True)
        data = b"".join(json.dumps(r).encode()+b"\r\n" for r in self.rows)
        (p / "design.json").write_text(json.dumps(self.design))
        totals = {}
        for actor in self.design["variants"]:
            group = [r for r in self.rows if r["actor"] == actor]
            totals[actor+"/n"] = len(group)
            totals[actor+"/pass"] = sum(r["success"] for r in group)
            totals[actor+"/fall"] = sum(r["fall"] for r in group)
        (p / "complete.json").write_text(json.dumps(dict(
            totals=totals, sha256=hashlib.sha256(data).hexdigest())))
        if compressed:
            (p / "stats.jsonl.gz").write_bytes(gzip.compress(data))
        else:
            (p / "stats.jsonl").write_bytes(data)

    def test_equal_gzip_with_references(self):
        self.design.update(reference=True)
        self.design["variants"].update(export=None, execution=None)
        for name in ("export", "execution"):
            self.rows.append(dict(self.a, actor=name, trajectory="4"*64, tilt=7.))
        self.save(compressed=True)
        result = check([self.path])
        self.assertTrue(result["wood_equal"])
        self.assertEqual(result["batches"][0]["counts"]["equal"], 1)

    def test_stress_veto_even_if_mat_improves(self):
        self.design["cases"].extend([[9, "short14", "wood", "bus"], [9, "short14", "mat", "bus"]])
        old = dict(self.a, stress="bus")
        new = dict(self.b, stress="bus", trigger=4, first10=23, tilt=46., trajectory="2"*64,
                   success=False, hard=["fall"], errors=["brake"], fall=True)
        self.rows.extend([new, old, dict(old, actor="t01", kind="mat"), dict(new, actor="code", kind="mat")])
        self.save()
        r = audit(self.path)
        self.assertFalse(r["wood_equal"])
        self.assertEqual(r["counts"]["n"], 2)
        self.assertEqual(r["by_stress"]["bus"]["lost_pass"], 1)
        self.assertEqual(r["by_family"][1]["new_tilt10"], 1)
        self.assertEqual(r["counts"]["new_fall"], 1)
        self.assertEqual(r["changes"][0]["new_hard_flags"], ["fall"])

    def test_veto_when_no_pass_lost(self):
        self.b.update(trajectory="2"*64, stop_mm=22., yaw=-4., vx_err=.03, jump=.25)
        self.save()
        r = audit(self.path)
        self.assertFalse(r["wood_equal"])
        self.assertEqual(r["counts"]["lost_pass"], 0)
        self.assertEqual(set(r["changes"][0]["worse"]), {"stop_mm", "yaw", "vx_err", "jump"})
        self.a.update(success=False, errors=["brake"])
        self.b.update(self.a, actor="t01", trajectory="2"*64)
        self.save()
        r = audit(self.path)
        self.assertFalse(r["wood_equal"])
        self.assertEqual(r["counts"]["changed_pass"], 0)
        self.assertFalse(r["changes"][0]["worse"])

    def test_invalid_data(self):
        original = deepcopy(self.design)
        for bad in ([], [self.a], [self.a, self.a, self.b], [self.a, dict(self.b, imu=20)],
                    [self.a, dict(self.b, trajectory="X")], [self.a, dict(self.b, vx_err=.11)],
                    [self.a, dict(self.b, tilt=float("inf"))], [self.a, dict(self.b, fall=True)]):
            with self.subTest(rows=bad):
                self.rows = bad
                self.save()
                with self.assertRaises(ValueError):
                    audit(self.path)
        self.rows = [self.a, self.b]
        self.design["cases"] *= 2
        self.save()
        with self.assertRaisesRegex(ValueError, "duplicate case"):
            audit(self.path)
        self.design = original
        self.save()
        with (self.path / "stats.jsonl").open("ab") as f:
            f.write(b" ")
        with self.assertRaises(ValueError):
            audit(self.path)

    def test_multiple_candidates_and_no_wood_are_not_evidence(self):
        self.design["variants"]["other"] = [2.] * 12
        self.save()
        with self.assertRaisesRegex(ValueError, "one candidate"):
            audit(self.path)
        del self.design["variants"]["other"]
        self.design["cases"][0][2] = "mat"
        self.save()
        with self.assertRaisesRegex(ValueError, "no wood"):
            audit(self.path)

    def test_mixed_batches_and_corrupt_archive(self):
        self.save()
        other = self.path / "other"
        self.b.update(trajectory="3"*64)
        self.design["variants"]["t01"][0] = .4
        self.save(path=other)
        with self.assertRaisesRegex(ValueError, "different candidates"):
            check([self.path, other])
        p = self.path / "stats.jsonl"
        p.write_bytes(p.read_bytes().replace(b"\r\n", b"\n"))
        with self.assertRaisesRegex(ValueError, "SHA-256"):
            audit(self.path)


if __name__ == "__main__":
    unittest.main()
