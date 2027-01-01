"""After-the-fact trajectory checks. These cases never enter search."""
import unittest
import numpy as np
from .lab import Lab,toggle,hashlib
from .summarize import read

class Replay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.b=Lab()
        cls.groups,cls.design,_=read("check")

    def test_key_events(self):
        for wait,key in ((77,148),(109,44)):
            clean,_=toggle(wait,False)
            flags,rejected=toggle(wait)
            self.assertEqual(rejected,[key])
            self.assertEqual(flags,clean)
            self.assertEqual(sum(flags),150+wait)
            self.assertEqual(flags[150+wait:], [0.]*200)

    def test_reproduced_pairs(self):
        # Earlier backward fall prevented and new forward fall. Both are
        # needed to test preservation of the refusal and the contact history.
        for seed in [9805024,9805079]:
            groups=[p for p in self.groups if p[0]["seed"]==seed and p[0]["kind"]=="wood"
                    and p[0]["wait"]==109 and not p[0]["prior"] and p[0]["stress"]=="base"]
            self.assertEqual(len(groups),1)
            for row in groups[0]:
                gains=self.design["variants"][row["actor"]]
                r,y=self.b.run(seed,109,g=gains)
                self.assertEqual(r['traj'],row['traj'])
                self.assertEqual(r['hold'],109)
                self.assertEqual(r['reason'],16 if r['fall_tick'] else 0)
                np.testing.assert_array_equal(y[150:259,50:64],np.tile(y[149,50:64],(109,1)))
                self.assertFalse(np.array_equal(y[149,:7],y[258,:7]))

    def test_prior_and_drop(self):
        for r in next(p for p in self.groups if p[0]["prior"]):
            row,y=self.b.run(r["seed"],109,True,g=self.design["variants"][r["actor"]])
            self.assertEqual(row["traj"],r["traj"])
        for r in next(p for p in self.groups if p[0]["stress"]=="drop"):
            row,y=self.b.run(r["seed"],109,False,"drop",g=self.design["variants"][r["actor"]])
            self.assertEqual(row["traj"],r["traj"])
            np.testing.assert_array_equal(y[281,50:64],y[280,50:64])

if __name__=="__main__":unittest.main()

