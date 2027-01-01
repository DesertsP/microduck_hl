"""Offline robot kinematics for commands with no matched teacher.
Keep both forward foot axes level and the mass center over foot centers.
Use the measured nominal simulated servo lag in quiet double support.
"""

import mujoco as mj
import numpy as np

from . import skills
from .arena import Arena


class FootPose:
    def __init__(self):
        s = Arena()
        x, _ = s.prepare(0, "sitstand")
        y = s.run(skills.build(), x[:50], skills.base("sitstand"))
        self.d = d = s.d
        self.m = s.m
        self.home = np.array(s.c.home)
        self.q = d.qpos[7:35:2] + d.qpos[8:35:2] - self.home
        self.bias = y[-1, 78:92] - self.home - self.q
        self.z0 = d.qpos[2]
        self.foot = d.geom_xpos[27].copy()
        self.cx = d.subtree_com[1, 0] - self.foot[0]
        self.slant = d.geom_xmat[27, 8]

    def pose(self, h=0.0, pitch=0.0, neck=0.0, cx=0.0, head=0.0):
        d = self.d
        d.qpos[:7] = [
            0.0,
            0.0,
            self.z0 - h,
            np.cos(pitch * 0.5),
            0.0,
            np.sin(pitch * 0.5),
            0.0,
        ]
        d.qpos[8:35:2] = 0.0
        q = self.q.copy()
        q[5] += neck
        q[6] += head

        def residual(angles):
            q[2:5] = angles
            q[11:14] = -angles
            d.qpos[7:35:2] = self.home + q
            mj.mj_forward(self.m, d)
            f = d.geom_xpos[27]
            return np.array(
                [
                    f[2] - self.foot[2],
                    d.subtree_com[1, 0] - f[0] - self.cx - cx,
                    (d.geom_xmat[27, 8] - self.slant) * 0.05,
                ]
            )

        a = self.q[2:5].copy()
        for _ in range(14):
            e = residual(a)
            if abs(e).max() < 1.0e-8:
                break
            jac = np.column_stack(
                [(residual(a + r) - e) / 0.00001 for r in np.eye(3) * 0.00001]
            )
            a -= np.clip(np.linalg.solve(jac, e), -0.3, 0.3)
        if abs(residual(a)).max() > 0.0001:
            raise ValueError(a)
        return q + self.bias


def trajectory(name, arg, model=None):
    geom = model or FootPose()
    h, amp, lean, neck, cx, dip = arg
    poses = []
    n = 12 if name == "crouch" else 20
    for i in range(1, n + 1):
        if name == "crouch":
            v = min(1.0, i / 4, (n - i) / 4)
        else:
            v = np.sin(i * 6 * np.pi / n)
        q = geom.pose(h * v, amp * v, neck * v, cx * v)
        q[2] += lean * v
        q[4] += dip * v
        q[11:14] = -q[2:5]
        poses.append(q)
    p = skills.base(name, n)
    p[64:] = np.ravel(poses)
    p[18] = 0.08
    return p
