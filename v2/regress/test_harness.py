"""Development-only parity and fault-injection tests for the V2 host boundary."""
import unittest

import numpy as np

from rise.lab import toggle
from sim.native import PKG
from .audit import pair_summary
from .harness import Harness, q09_monitor, schedule


class Matrix(unittest.TestCase):
    def test_no_duplicate_identity(self):
        cases = list(schedule(9650000, 32))
        self.assertEqual(len(cases), 2984)
        self.assertEqual(len(cases), len(set(cases)))
        groups = {key: {s for group, s, *_ in cases if group == key}
                  for key in ("reverse", "reverse_stress", "rise")}
        self.assertEqual(len(set().union(*groups.values())), 32 + 12 + 32)

    def test_buttons(self):
        for n, ignored in ((77, 148), (109, 44), (250, 44)):
            flags, early = toggle(n)
            self.assertEqual(early, [ignored])
            self.assertEqual(flags, [1.] * (150 + n) + [0.] * 200)


class Host(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.h = Harness(q09_monitor(), [0.] * 12)
        # Faults used only in this test. No change to the q09 skill or DLL.
        synth = (PKG / "controller.c").read_text(encoding="utf8") + """
        API void tune(const double*k){(void)k;}
        API int adaptive(const double*p,double*s,const double*o,double*u){
            if(s[4095]==59.)return lockout(s, 99);
            s[4095]+=1.;
            return control(p,s,o,u);
        }
        """
        cls.reject = Harness(synth, [0.] * 12)

    def same(self, case):
        a, full = self.h.run(case, "code")
        b, y = self.h.run(case, "candidate")
        self.assertEqual(full.shape[1], 96)
        np.testing.assert_array_equal(full, y)
        self.assertEqual(a, {**b, "actor": "code"})
        return b, y

    def test_walk_seat_walk(self):
        row, y = self.same(("rise", 9651000, 109, True, "base", "wood"))
        self.assertTrue(row["resumed"])
        self.assertEqual(row["pre_length"], 230)
        self.assertEqual(row["hold"], 109)
        self.assertEqual(row["rise_start"], 489)
        self.assertEqual(row["handoff"], 689)
        self.assertGreater(self.h.walk[-1], 0)
        np.testing.assert_array_equal(y[380:489, 50:64], np.tile(y[379, 50:64], (109, 1)))
        self.assertFalse(np.array_equal(y[379, :7], y[488, :7]))

    def test_hold_locked_no_post_walk(self):
        row, y = self.same(("rise", 9651001, 109, False, "combo", "wood"))
        self.assertTrue(row["fall"] and row["refused"])
        self.assertFalse(row["resumed"])
        self.assertEqual(row["reason"], 16)
        self.assertEqual(row["audit_hard"], [])
        self.assertEqual(row["walk_nonfoot_n"], 0.)
        self.assertEqual(row["walk_slip_mm"], 0.)
        self.assertEqual(row["walk_jump"], 0.)
        self.assertEqual(row["actual_refusal_tick"], row["rise_start"] + row["rejected"] + 1)
        np.testing.assert_array_equal(y[281, 50:64], y[280, 50:64])
        t = row["actual_refusal_tick"]
        np.testing.assert_array_equal(y[t:, 50:64], np.tile(y[t - 1, 50:64], (len(y) - t, 1)))

    def test_skipped_tick_extends_handoff(self):
        row, y = self.same(("rise", 9651000, 109, False, "drop", "wood"))
        self.assertTrue(row["resumed"])
        self.assertEqual(row["handoff"], row["rise_start"] + 201)
        np.testing.assert_array_equal(y[281, 50:64], y[280, 50:64])

    def test_reverse_weak_and_return(self):
        for case in [
            ("reverse", 9650000, 160, "enter", "base"),
            ("reverse_stress", 9650512, "return", "mat", "combo"),
            ("reverse", 9650003, "jitter", "wood", "base"),
        ]:
            self.same(case)

    def test_refusal_is_not_physical_fall(self):
        r, y = self.reject.run(("reverse", 9650000, 36, "wood", "base"), "candidate")
        self.assertEqual(len(y), 60)
        self.assertEqual(r["ticks"], 59)
        self.assertTrue(r["refused"] and not r["fall"])
        self.assertIn("invalid", r["hard"])
        self.assertEqual(r["reason"], 99)
        row, z = self.reject.run(("rise", 9651000, 109, False, "drop", "wood"), "candidate")
        self.assertTrue(row["refused"])
        self.assertIn("refusal", row["hard"])
        self.assertEqual(row["walk_reason"], 99)
        self.assertEqual(row["actual_refusal_tick"], row["handoff"] + 59)

    def test_gate(self):
        a, _ = self.h.run(("reverse", 9650000, 36, "wood", "base"), "code")
        self.assertTrue(a["success"])
        b = {**a, "trajectory": "1" * 64}
        self.assertEqual(pair_summary((a, b))[1], ["wood_changed"])
        failed = {**a, "success": False, "hard": ["slide"]}
        self.assertEqual(pair_summary((failed, b))[1], [])
        new = {**b, "success": False, "hard": ["invalid"], "refused": True}
        self.assertIn("invalid", pair_summary((failed, new))[1])
        self.assertIn("fall", pair_summary((failed, {**new, "hard": ["fall"], "fall": True}))[1])


if __name__ == "__main__":
    unittest.main()
