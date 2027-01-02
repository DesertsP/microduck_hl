import ctypes as ct
import unittest

import numpy as np

from experiment01 import guarded
from experiment01.build import CACHE


class GuardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # The guard emits C source before the compiler creates its cache.
        CACHE.mkdir(parents=True, exist_ok=True)
        fn = guarded.build()
        fn.argtypes = [ct.c_void_p] * 4
        cls.fn = fn

    def setUp(self):
        self.p = np.r_[np.zeros(272), np.full(500, 127.0)]
        self.s = np.zeros(4096)
        self.o = np.zeros(61)
        self.o[3] = -1
        self.u = np.empty(14)

    def tick(self, flags=127):
        t = int(self.s[300])
        self.p[272 + t] = flags
        self.fn(*(a.ctypes.data for a in (self.p, self.s, self.o, self.u)))
        return int(self.s[1024 + t])

    def test_no_clearance_or_no_permit(self):
        for bit in (32, 64):
            for _ in range(120):
                self.assertEqual(self.tick(127 - bit), 1)
                self.assertEqual(self.s[2], 0)
        for _ in range(11):
            self.assertEqual(self.tick(), 1)
        self.assertEqual(self.tick(), 0)
        self.assertEqual(self.s[2], 1)
        self.assertEqual(self.tick(63), 2)
        for _ in range(100):
            self.assertEqual(self.tick(), 2)
        self.assertEqual(self.s[0], 7)
        self.assertEqual(self.s[2], 1)

    def test_all_bus_faults_latch(self):
        for bit in (1, 2, 4, 8, 16):
            self.s.fill(0)
            self.assertEqual(self.tick(127 - bit), 2)
            self.assertEqual(self.tick(), 2)
            self.assertEqual(self.s[2], 0)

    def test_invalid_gravity_and_nonfinite(self):
        for i, value in ((3, 0.0), (6, np.nan), (19, np.inf), (48, np.nan)):
            self.setUp()
            self.o[i] = value
            self.assertEqual(self.tick(), 2)

    def test_rotation_waits_and_ambiguous_pose_exits(self):
        self.o[1] = 1.0
        for _ in range(90):
            self.assertEqual(self.tick(), 1)
        self.o[1] = 0
        self.o[3] = 0
        self.o[5] = 1
        for _ in range(90):
            self.tick()
        self.assertEqual(self.s[0], 7)
        self.assertEqual(self.s[9], 6)
