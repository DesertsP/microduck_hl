"""Structural regression checks. No simulation, no formal inputs."""
import unittest
from . import repaired, settle
from .ab_history import guard


class Workspace(unittest.TestCase):
    def test_indirect_vibration_buffer(self):
        src,_ = repaired.build("Q33R")
        self.assertIn("#define VCHAN 20", src)
        self.assertIn("a+110+j*9", src)
        vibration = {110+j*9+i for j in range(20) for i in range(9)}
        scratch = {107,108,109,290}
        self.assertFalse(vibration & scratch)
        self.assertLess(3800+max(scratch | vibration),4096)
        self.assertNotIn("a[110]", src)
        self.assertIn("a[290]",src)

    def test_ablation(self):
        old,gains = settle.build("Q33")
        repaired_src,new_gains = repaired.build("Q33R")
        self.assertEqual(gains,new_gains)
        self.assertEqual(old, repaired_src.replace("a[290]","a[110]"))

    def test_g37_duration(self):
        src,knobs=repaired.build("P37")
        base,gains=guard.build("G37")
        self.assertEqual(knobs,gains)
        self.assertIn("if(wake)a[22]=218.+13.;",src)
        self.assertIn("int wake=wake_b(o,a);",src)
        self.assertEqual(base.count("a[109]"),src.count("a[109]"))
        self.assertEqual(src[:42258],base[:42258])
