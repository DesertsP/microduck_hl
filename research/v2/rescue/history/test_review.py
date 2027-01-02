"""Synthetic scoring boundary checks, no simulator or archived runs."""
import unittest

from .review import BANDS, add_pair, band, outcome


def example(mm, *, kind='mat', trajectory='b', hard=(), errors=(), jump=.1):
    flags = list(hard) + (['slide'] if mm > 50 else [])
    return dict(seed=9660000, kind=kind, task='short14', stress='base', imu=0, lag=15,
                family=0, surface=[1.], trajectory=trajectory, slip_mm=mm, jump=jump,
                hard=flags, errors=list(errors), fall='fall' in flags, refused='invalid' in flags,
                success=not (flags or errors))


class TestReview(unittest.TestCase):
    def test_bands(self):
        self.assertEqual(tuple(map(band, (30, 50, 80, 100, 100.01))), BANDS)
        for mm in (-1, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                band(mm)

    def test_only_slide(self):
        before = example(10, trajectory='a')
        for mm, strict, graded in [(50, 1, 1), (50.001, 0, 1), (100, 0, 1), (101, 0, 0)]:
            x = example(mm)
            self.assertEqual([outcome(x)[k] for k in ('pass50', 'pass100', 'no_slide')],
                             [strict, graded, 1])
            self.assertEqual(add_pair(before, x)[0]['veto'], 0)

    def test_unrelated_regressions(self):
        q = example(20, trajectory='a')
        self.assertEqual(outcome(example(68, errors=['brake']))['no_slide'], 0)
        for hard in ('fall', 'invalid', 'limit', 'support', 'no_lift', 'solver'):
            x = example(68, hard=[hard])
            self.assertEqual(outcome(x)['pass100'], 0)
            self.assertEqual(outcome(x)['no_slide'], 0)
            self.assertEqual(add_pair(q, x)[0]['veto'], 1)
        self.assertEqual(add_pair(q, example(64, jump=.43))[0]['veto'], 1)
        wood = example(31, kind='wood', trajectory='a')
        self.assertEqual(add_pair(wood, example(30, kind='wood'))[0]['veto'], 1)

    def test_pairing(self):
        with self.assertRaises(ValueError):
            add_pair(example(20), example(20, kind='wood'))
        bad = example(80)
        bad['hard'] = []
        with self.assertRaises(ValueError):
            outcome(bad)
