"""Skill physics. Retain the exact randomized 16-body robot and add one free ball."""

import ctypes as ct
import hashlib
import os
from pathlib import Path

import mujoco as mj
import numpy as np

from lab.assets import LOCAL

from .build import CACHE, compile_c
from .drives import configure
from .rise_world import Rise
from .simulator import HERE, Sim, inputs
from .skill_models import DURATION


def arena_engine(ref):
    src = Path(ref.lib._name)
    path = src.with_name(src.stem.rsplit("-", 1)[0] + ".c")
    code = path.read_text()
    code = code.replace("m->nq!=35 || m->nv!=34", "m->nq!=42 || m->nv!=40").replace(
        "m->nbody!=16", "m->nbody!=17"
    )
    code = code.replace(
        "API int rollout(", (HERE / "arena.c").read_text() + "\nAPI int rollout("
    )
    code = code.replace(
        "if(g<0 || ct->efc_address<0)", "if(g<0 || g==m->ngeom-1 || ct->efc_address<0)"
    )
    code = code.replace("      step(m,d);", "      step(m,d);telemetry(m,d,force,t,k);")
    assert code.count("telemetry(m,d,force,t,k);") == 1
    body = code.encode()
    target = CACHE / ("arena-" + hashlib.sha256(body).hexdigest()[:12] + ".c")
    if not target.exists():
        tmp = target.with_suffix(f".{os.getpid()}.tmp")
        tmp.write_bytes(body)
        try:
            tmp.rename(target)
        except FileExistsError:
            tmp.unlink()
    return compile_c(target, True)


class Arena(Sim):
    def __init__(self):
        self.ref = ref = Rise()
        Sim.__init__(self, arena_engine(ref))
        self.lib.attach.argtypes = [ct.c_void_p] * 4
        self.lib.attach.restype = None
        self.lib.trace_to.argtypes = [ct.c_void_p] * 2
        self.lib.trace_to.restype = None
        spec = mj.MjSpec.from_file(str(LOCAL / "robot" / "scene_walk_backlash.xml"))
        for k in list(spec.keys):
            spec.delete(k)
        for g in spec.geoms:
            if g.name == "floor":
                g.conaffinity = 5
            if (
                g.group == 2
                and g.contype == 0
                and g.parent.name not in ("ankle_left", "ankle_right")
            ):
                g.contype, g.conaffinity = 4, 0
                g.condim, g.priority = 3, 1
        b = spec.worldbody.add_body(
            name="ball",
            pos=(2, 0, 0.035),
            ipos=(0, 0, 0),
            mass=0.015,
            inertia=(1.225e-5,) * 3,
            explicitinertial=True,
        )
        b.add_freejoint()
        b.add_geom(
            name="ball_geom",
            type=mj.mjtGeom.mjGEOM_SPHERE,
            size=(0.035, 0, 0),
            condim=6,
            friction=(0.5, 0.005, 0.0006),
        )
        self.m = m = spec.compile()
        assert m.nbody == 17 and m.nq == 42 and m.geom("ball_geom").id == m.ngeom - 1
        assert tuple(ref.w.feet) == (27, 73)
        for k in (
            "integrator",
            "iterations",
            "ls_iterations",
            "cone",
            "impratio",
            "timestep",
        ):
            setattr(m.opt, k, getattr(ref.m.opt, k))
        for k in (
            "geom_contype",
            "geom_conaffinity",
            "geom_condim",
            "geom_priority",
            "body_contype",
            "body_conaffinity",
        ):
            a = getattr(ref.m, k)
            getattr(m, k)[: len(a)] = a
        self.tips = np.zeros((2, 193))
        for j, g in enumerate(ref.w.feet):
            v = ref.verts[g]
            normals = np.array(
                [
                    [a, b, c]
                    for a in [-1, 0, 1]
                    for b in [-1, 0, 1]
                    for c in [-1, 0, 1]
                    if a or b or c
                ]
            )
            points = v[np.unique((normals @ v.T).argmin(1))]
            self.tips[j, 0] = len(points)
            self.tips[j, 1 : 1 + 3 * len(points)] = points.ravel()
        self.d = mj.MjData(m)

    def prepare(self, i, name, world="nominal", profile="export", fam=None):
        n = DURATION[name]
        x, _ = inputs(i, n + 150, 0.0, bool(i))
        if name == "sitstand":
            x[50:150, 0] = 1.0
        if name in ("ground_pick", "crouch"):
            phase = np.arange(n) * (0.7 / n)
            x[50 : 50 + n, 0] = np.cos(2 * np.pi * phase)
            x[50 : 50 + n, 1] = np.sin(2 * np.pi * phase)
        ref = self.ref
        h = configure(ref, i, ref.grid[world], len(x))
        if fam is not None and i % 4 != fam:
            raise ValueError("family")
        self.c = ref.c
        self.attached = ref.attached
        self.lib.attach(*(a.ctypes.data for a in self.attached))
        if name == "crouch":
            self.c.scale = 0.8
        if name == "crouch" or profile == "execution":
            self.c.head, self.c.legs = 0.5, 0.7
        m, d = self.m, self.d
        for k in (
            "body_mass",
            "body_inertia",
            "body_iquat",
            "body_ipos",
            "body_pos",
            "geom_pos",
            "geom_friction",
            "geom_solref",
            "geom_solimp",
            "actuator_gainprm",
            "actuator_biasprm",
            "actuator_forcelimited",
            "actuator_ctrllimited",
            "dof_armature",
            "dof_damping",
            "dof_frictionloss",
            "dof_solref",
            "dof_solimp",
            "jnt_axis",
            "jnt_range",
        ):
            a = getattr(ref.m, k)
            getattr(m, k)[: len(a)] = a
        rng = np.random.default_rng([i, 52321])
        m.geom_friction[ref.hulls, 0] = rng.uniform(0.5, 1.1) if i else 0.8
        mj.mj_setConst(m, d)
        mj.mj_resetData(m, d)
        d.qpos[:35] = ref.d.qpos
        if name.startswith("kick"):
            dx, dy = rng.uniform(-1, 1, 2) * [0.008, 0.010] if i else [0.0, 0.0]
            d.qpos[35:38] = [
                0.082 + dx,
                (0.043 + dy) * (1 if name == "kick_left" else -1),
                0.035,
            ]
        mj.mj_forward(m, d)
        self.trace = np.zeros((len(x), 32))
        self.lib.trace_to(self.trace.ctypes.data, self.tips.ctypes.data)
        return x, h
