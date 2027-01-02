import unittest

from microduck.eval.revision import dual, grade


class Revision(unittest.TestCase):
    def test_reclassify(self):
        for x in (0.30, 0.3000001, 0.50, 0.5000001):
            for hard in ([], ["fall"], ["limit"]):
                for other in ([], ["distance"], ["heading", "steps"]):
                    r = {
                        "task": "long",
                        "peak_lateral": x,
                        "hard": hard,
                        "errors": sorted(other + (["lateral"] if x > 0.3 else [])),
                        "success": not (hard or other or x > 0.3),
                    }
                    self.assertEqual(grade(r, 0.3), r)
                    self.assertEqual(dual(r)["advanced30"], r["success"])
                    self.assertEqual(dual(r)["success"], not (hard or other or x > 0.5))
                    self.assertEqual(grade(r)["hard"], hard)
                    self.assertEqual(set(grade(r)["errors"]) - {"lateral"}, set(other))
                    self.assertEqual("lateral" in r["errors"], x > 0.3)

    def test_other(self):
        for name in ("short", "stand", "cycle"):
            row = {"task": name, "errors": ["lateral"], "success": False}
            self.assertEqual(grade(row), row)
