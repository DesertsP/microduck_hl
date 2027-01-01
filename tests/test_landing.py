import ctypes as ct
import unittest

import numpy as np

from experiment01 import direction
from experiment01.simulator import HERE


class InertialFeedback(unittest.TestCase):
    def test_control_surface(self):
        source = (
            (HERE / "landing.h")
            .read_text()
            .replace("static void landing", "__declspec(dllexport) void landing")
        )
        fn = direction.library("#include <math.h>\n" + source, "correction").landing
        fn.argtypes = [ct.c_void_p, ct.c_int, ct.c_void_p, ct.c_void_p]
        rng = np.random.default_rng(54)
        for scale in (0.0, 1.0, 2.4):
            for j in range(-1, 41):
                p = rng.standard_normal(240)
                p[1:3] = 11, 5
                p[120:160] *= scale
                o = rng.standard_normal(61)
                u = np.zeros(14)
                fn(p.ctypes.data, j + 55 - 6, o.ctypes.data, u.ctypes.data)
                if j < 0 or j >= 40:
                    np.testing.assert_array_equal(u, 0)
                    continue
                h = np.clip((j - 3) / 10, 0, 3)
                ref = p[160:].reshape(40, 2)[j]
                obs = np.clip(
                    (o[[3, 1]] - ref) * [1, 0.06], [-0.22, -0.19], [0.22, 0.19]
                )
                k = min(int(h), 2)
                g = p[120:160].reshape(4, 5, 2)
                taper = min((j + 1) / 4, (40 - j) / 9, 1)
                expected = np.clip(
                    (g[k] * (1 - h + k) + g[k + 1] * (h - k)) @ obs * taper, -0.3, 0.3
                )
                np.testing.assert_allclose(u[2:7], expected, rtol=0, atol=1e-12)
                np.testing.assert_array_equal(u[11:14], -u[2:5])
