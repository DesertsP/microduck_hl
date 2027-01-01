import unittest

from . import guard
from .review import Case, Score, changed, grade, band


def sample(mm, errors=(), other=(), jump=0.1):
    hard = list(other) + (["slide"] if mm > 50 else [])
    return Score(hard, errors, mm, jump, False, 30, .1, .8, 7, None)


class TestHistory(unittest.TestCase):
    def test_boundaries_and_causes(self):
        for i, mm in enumerate((30, 50, 80, 100, 101)):
            self.assertEqual(band(mm), i)
            self.assertEqual(grade(sample(mm)), (i < 2, i < 4, True))
            self.assertFalse(any(grade(sample(mm, errors=["brake"]))))
            self.assertFalse(any(grade(sample(mm, other=["fall"]))))

    def test_same_pair(self):
        def diff(a, b):
            return changed(Case("dev", (9610000, "short20", "wood", "base"), a, b, True, False))

        d = diff(sample(25), sample(63, other=["support"], jump=.41))
        self.assertEqual((d["wood_changed"], d["new_50"], d["new_other_hard"], d["new_jump"]), (1, 1, 1, 1))
        d = diff(sample(75, other=["fall"]), sample(101))
        self.assertEqual((d["saved"], d["full_rescue_50"], d["full_rescue_100"], d["full_rescue_omit"]), (1, 0, 0, 1))
        self.assertEqual((d["new_50"], d["new_80"], d["new_100"]), (0, 1, 1))
        d = diff(sample(25, errors=["brake"]), sample(30))
        self.assertEqual((d["gained_50"], d["full_rescue_50"]), (1, 0))

    def test_source_identity(self):
        expected = {
            "G33": "f5fac7dffe5bb63b48ca6dea4b86aca4561a5dc92e2843edd50caecc6358b9d6",
            "G37": "2ffa4ab9ed3df8c63b66f0b3fdffb0fdd2d40cb769e2841bae99fcf1f7a02fed",
        }
        for name, fingerprint in expected.items():
            src, k = guard.build(name)
            self.assertEqual(guard.sha(src.encode()), fingerprint)
            self.assertEqual(len(k), 12)
            self.assertEqual(src.count("API int adaptive("), 1)
            self.assertEqual(src.count("API void tune("), 1)
