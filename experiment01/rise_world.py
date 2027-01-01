"""Development environment for recumbent recovery only.
The walk XML has no head-floor contacts. Explicitly enable convex floor
contact on the visual parts and retain the original feet and self-collision.
The result is separate from registered scoring and never used for walking scores.
"""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import ctypes as ct
import hashlib

import mujoco as mj
import numpy as np

from lab.assets import LOCAL

from .build import CACHE, compile_c
from .drive_engine import Bench, source
from .drives import cases, configure
from .simulator import Sim, inputs, rotation


def engine():
    code = source()
    a = "if(leg<0){if(f[0]>.2)return 4;continue;}"
    b = "if(leg<0){out[94]+=f[0];continue;}"
    if code.count(a) != 1:
        raise ValueError
    code = code.replace(a, b).replace("o[94]=obs[48];o[95]=stop;", "o[94]=0.;o[95]=0.;")
    code = code.replace(
        "    if(!(o[2]>=.07 && (1.-2.*(o[4]*o[4]+o[5]*o[5]))>=.7071067811865476))status|=2;",
        "    if(!(o[2]>=.003 && o[2]<=.45))status|=2;",
    )
    code = code.replace(
        "      step(m,d);",
        """      step(m,d);
      double maxvel=0.;
      for(int q=0;q<14;q++){
         double v=fabs(d->qvel[6+q*2]);
         if(v>maxvel)maxvel=v;
      }
      if(maxvel>o[95])o[95]=maxvel;""",
    )
    if "707106781" in code:
        raise ValueError("termination")
    content = code.encode()
    path = CACHE / ("rise-" + hashlib.sha256(content).hexdigest()[:12] + ".c")
    if not path.exists():
        tmp = path.with_suffix(f".{os.getpid()}.tmp")
        tmp.write_bytes(content)
        try:
            tmp.rename(path)
        except FileExistsError:
            tmp.unlink()
    return compile_c(path, True)


class Rise(Bench):
    def __init__(self):
        Sim.__init__(self, engine())
        self.lib.attach.argtypes = [ct.c_void_p] * 4
        self.lib.attach.restype = None
        spec = mj.MjSpec.from_file(str(LOCAL / "robot" / "scene_walk_backlash.xml"))
        for g in spec.geoms:
            if g.name == "floor":
                g.conaffinity = 5
            if (
                g.group == 2
                and g.contype == 0
                and g.parent.name not in ("ankle_left", "ankle_right")
            ):
                g.contype = 4
                g.conaffinity = 0
                g.condim = 3
                g.priority = 1
        m = spec.compile()
        ref = self.m
        for k in (
            "body_mass",
            "body_inertia",
            "body_iquat",
            "body_ipos",
            "actuator_gainprm",
            "actuator_biasprm",
            "actuator_forcelimited",
            "actuator_ctrllimited",
            "dof_armature",
            "dof_damping",
            "dof_solref",
            "dof_solimp",
        ):
            getattr(m, k)[:] = getattr(ref, k)
        for k in (
            "integrator",
            "iterations",
            "ls_iterations",
            "cone",
            "impratio",
            "timestep",
        ):
            setattr(m.opt, k, getattr(ref.opt, k))
        foot = self.w.feet
        assert [m.geom(i).name for i in foot] == [
            "left_foot_collision",
            "right_foot_collision",
        ]
        m.geom_condim[foot] = 3
        m.geom_priority[foot] = 1
        assert np.array_equal(m.body_mass, ref.body_mass)
        self.m = self.w.m = m
        self.grid = cases()
        self.hulls = np.flatnonzero(m.geom_contype == 4)
        self.verts = {}
        for i in [*self.hulls, *foot]:
            mid = m.geom_dataid[i]
            a, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
            start, num = m.mesh_graphadr[mid], 0
            if start >= 0:
                num = m.mesh_graph[start]
            if num > 0:
                nv = m.mesh_graph[start + 2 + num : start + 2 + 2 * num]
                if nv.min() >= 0 and nv.max() < n:
                    self.verts[i] = m.mesh_vert[a + nv].astype(float)
                    continue
            self.verts[i] = m.mesh_vert[a : a + n].astype(float)
        self.floorcache = {}

    def bottom(self):
        d = self.d
        return min(
            float((v @ d.geom_xmat[i, 6:9]).min() + d.geom_xpos[i, 2])
            for i, v in self.verts.items()
        )

    def pose(self, seed, side, n=260, world="nominal", level=1.0, settled=True):
        # Same initial pose and disturbances for all candidate policies.
        x, _ = inputs(seed, n, 0.0, bool(seed))
        h = configure(self, seed, self.grid[world], n)
        d, m = self.d, self.m
        roll, pitch = {
            "front": (0.0, 90.0),
            "back": (0.0, -90.0),
            "left": (-90.0, 0.0),
            "right": (90.0, 0.0),
            "up": (0.0, 0.0),
        }[side]
        rng = np.random.default_rng([seed, 411])
        angles = np.array([roll, pitch, 0.0])
        if seed and side != "up":
            angles += rng.uniform(-1, 1, 3) * [8.0, 8.0, 25.0] * np.float64(level)
            d.qpos[7::2] += rng.uniform(-0.08, 0.08, 14) * level
            m.geom_friction[self.hulls, 0] = rng.uniform(0.5, 1.1)
        else:
            m.geom_friction[self.hulls, 0] = 0.8
        if side != "up":
            mj.mju_mat2Quat(d.qpos[3:7], rotation(np.deg2rad(angles)).ravel())
            mj.mj_forward(m, d)
            d.qpos[2] += (0.002 if settled else 0.04) - self.bottom()
            mj.mj_forward(m, d)
        return x, h
