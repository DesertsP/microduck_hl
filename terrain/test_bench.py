"""Offline tests. Only the local, signed-off C inputs and bundled constants are needed."""
import unittest
import hashlib
import json
import numpy as np
from .bench import Bench, HERE, commands, physical

class Lab(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.b=Bench()
        cls.k=json.loads((HERE/"shortlist.json").read_text())["p37"]

    def test_reset_and_unmodified_wood(self):
        b=self.b
        for seed,task in [(9600061,"short30"),(9600062,"turnR"),(9600063,"left"),(9600064,"short14")]:
            x,_,_=commands(seed,task)
            b.rt.sim.reset(seed,seed%4,"export")
            original=b.rt.sim.run(b.rt.policies["code"],x,b.rt.params)
            b.run(seed,task,"shear","combo")
            r=b.run(seed,task,"wood")
            self.assertEqual(hashlib.sha256(original).hexdigest(),r["trajectory"])
            a=b.run(seed,task,"wood",actor="adaptive",knobs=self.k)
            self.assertEqual(a["trigger"],0)
            self.assertEqual(a["trajectory"],r["trajectory"])

    def test_rms(self):
        r=self.b.run(9600000,"short14","wood")
        self.assertAlmostEqual(r['vx_err'],.04825542,places=6)

    def test_fail_closed(self):
        with self.assertRaises(ValueError):
            self.b.run(0,"short20","wood",actor="adaptive",knobs=[np.nan]*12)
        with self.assertRaises(ValueError):
            self.b.run(0,"short20","wood","bogus")

    def test_offsets_drops_and_exposure(self):
        seed=9600007
        c,z=physical(seed,"short14","mat","zero")
        self.assertEqual(np.flatnonzero(z).tolist(),[4,13])
        self.assertEqual(z[4],-z[13])
        base,y,a=self.b.run(seed,"short14","wood",trace=True)
        combo,v,_=self.b.run(seed,"short14","wood","combo",trace=True)
        self.assertGreater(combo["drops"],0)
        self.assertEqual(combo["soft_frames"],0)
        self.assertFalse(np.array_equal(y[45,:7],v[45,:7]))
        self.assertLess(np.max(abs(v[:,78:92]-np.clip(v[:,64:78],self.b.sim.c.low[:],
                                                        self.b.sim.c.high[:]))),1e-8)
        self.assertTrue(self.b.run(9600000,"short14","enter")["edge"])
        self.assertGreater(self.b.run(9600000,"short14","split")["straddle"],0)

if __name__=="__main__":unittest.main()
