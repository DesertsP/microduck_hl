"""Check the actual merged mapper at its input and clock boundaries."""
import ctypes as ct
import unittest
import numpy as np
from .join import compose,t

class Mapping(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        source,_=compose()
        cls.dll=ct.CDLL(str(t.compile_text("rr_boundary",source+"""
API int inspect_map(double*s,double*o,double*z){return rr_command(s,o,z);}
""")))
        cls.dll.inspect_map.argtypes=[ct.c_void_p]*3
        cls.dll.duck_reset.argtypes=[ct.c_void_p]
        cls.dll.duck_reset.restype=None

    def setUp(self):
        self.state=np.zeros(4096)
        self.obs=np.zeros(61)
        self.obs[48]=-.03
        self.state[3702]=-.075

    def step(self):
        target=np.full(61,50.)
        before=self.obs.copy()
        rc=self.dll.inspect_map(self.state.ctypes.data,self.obs.ctypes.data,target.ctypes.data)
        np.testing.assert_array_equal(self.obs,before)
        if rc:
            np.testing.assert_array_equal(np.delete(target,48),np.delete(self.obs,48))
        return rc,target[48]

    def test_limits_and_duration(self):
        # Inject an already armed state to isolate gating and the bounded pulse.
        self.state[3701]=128
        events=[self.step() for _ in range(92)]
        self.assertEqual([x for x,y in events],[0]+[1]*90+[0])
        a=np.array([y for x,y in events if x])
        self.assertAlmostEqual(a.min(),-.075)
        self.assertLessEqual(abs(np.diff(np.r_[-.03,a,-.03])).max(),.003751)

    def test_command_change_clears_history(self):
        for i,v in [(48,-.035),(48,-.02),(48,0),(48,.16),(49,.01),(50,-.04)]:
            self.setUp()
            self.obs[i]=v
            self.state[3701]=145
            self.assertFalse(self.step()[0])
            self.assertFalse(self.state[3701:3734].any())

    def test_mapper_ownership_and_full_reset(self):
        self.state[:3700]=31.
        self.state[3734:]=47.
        for _ in range(231):self.step()
        self.assertTrue((self.state[:3700]==31.).all())
        self.assertTrue((self.state[3734:]==47.).all())
        self.dll.duck_reset(self.state.ctypes.data)
        self.assertFalse(self.state.any())

    def test_single_dispatch(self):
        src,_=compose()
        block=src.split("API int adaptive(")[1]
        self.assertEqual(block.count("control(p,s,"),1)
        self.assertIn("if(ret||s[0]!=NORMAL)return ret;",block)
        self.assertIn("rr_command(s,o,mapped) && a[22]<=0.",block)
        self.assertTrue(src.startswith(t.BASE))
