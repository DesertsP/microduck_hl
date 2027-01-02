"""Skill and four-way recovery simulation fixture backed by ``sim/engine/``."""
import ctypes as ct
import hashlib

import mujoco as mj
import numpy as np

from ..compiler import compile_source
from ..compiler import mujoco_shared_library as shared_library


def compile_text(name, code, headers_needed=False):
    return compile_source(name, code, mujoco_headers=headers_needed)
from ..paths import SIM_DIR as LOCAL
from ..paths import SIM_ENGINE_DIR as HERE
from ..physics import SimCase as Case
from ..render.viewer import Recorded
from ..scoring import angles, sliding
from .walk import Controller, Sim, inputs, rotation


DURATION = {
    "sitstand": 200,
    "ground_pick": 140,
    "kick_left": 25,
    "kick_right": 25,
    "crouch": 175,
    "roulade": 50,
    "idle_chest": 200,
    "hop_stable": 60,
}


HOOK = r"""
/* Worker-local. The evaluation driver binds fresh arrays each rollout.
   Controller ABI unchanged. No extra input to the policy. */
static const double *ax,*mod,*fault;
static double *health,heat[14];
static int tick;
API void attach(const double*a,const double*m,const double*f,double*h){
    int i;
    ax=a;mod=m;fault=f;health=h;
    for(i=0;i<14;i++)heat[i]=m[6];
}
"""

POWER_C = r"""
  double sec=d->time;
  double bas=c->voltage;
  if(mod[0]>0.){
    double r=sec/mod[0];
    if(r>1.)r=1.;
    bas=bas+r*(mod[1]-bas);
  }
  double vin=bas-c->drop*sum;
  double *logrow=health+tick*32;
  logrow[0]=bas;
  logrow[1]=vin;
  if(vin<mod[2]){vin=mod[2];logrow[3]+=1.;}
  logrow[2]=vin;
"""

MOTOR = r"""
    /* stall torque scales as K/R, no-load speed as 1/K */
    double loss=0.;
    if(mod[4]>0.){
      double a=heat[i];
      if(mod[5]>0.)a+=sec/mod[5];
      if(a>1.)a=1.;
      loss=ax[56+i]*a;
    }
    double rate=ax[14+i];
    double kt=p[11]/rate;
    double R=p[12]/(rate*ax[i]*(1.-loss));
    d->ctrl[i]=kt*(vin*pwm-kt*v)/R;
    double effort=d->ctrl[i]/mod[7];
    if(mod[4]>0.)heat[i]+=(effort*effort-heat[i])*(m->opt.timestep/mod[4]);
    logrow[4+i]=loss;
    logrow[18+i]+=d->ctrl[i]*d->ctrl[i]/c->ticks;
"""

SETUP = r"""
  double last[14],cmd[14];
  for(i=0;i<16;i++)memcpy(queue[i],goal,sizeof(goal));
  memcpy(last,goal,sizeof(goal));
"""
QUEUE = r"""
    tick=t;
    for(i=0;i<14;i++){
      double f=fault[14*t+i];
      cmd[i]=f<0.?last[i]:o[78+i];
      last[i]=cmd[i];
    }
    for(k=0;k<(int)c->ticks;k++){
      for(i=0;i<14;i++){
        int extra=(int)fault[t*14+i];
        if(extra<0)extra=0;
        int length=lag+(int)ax[42+i]+extra;
        if(length<1 || length>15)return -2;
        double delayed=queue[(idx+16-length)%16][i];
        goal[i]+=clamp(delayed-goal[i],-limit,limit);
      }
      memcpy(queue[idx],cmd,sizeof(goal));
      idx=(idx+1)%16;
"""


def source():
    text = (HERE / "engine.c").read_text("utf8")

    def change(a, b):
        nonlocal text
        if text.count(a) != 1:
            raise RuntimeError(a)
        text = text.replace(a, b)

    def substitute(a, b, body):
        change(text[text.index(a) : text.index(b, text.index(a))], body)

    change("API int inspect(", HOOK + "\nAPI int inspect(")
    substitute("  double vin=c->voltage", "  for(i=0;i<14;i++){", POWER_C)
    change("    d->ctrl[i]=p[11]*(vin*pwm-p[11]*v)/p[12];", MOTOR)
    change(")*c->kp*.166*p[0]", ")*c->kp*.166*p[0]*ax[28+i]")
    change("-c->home[i]+c->bias[i]", "-c->home[i]-ax[70+i]+c->bias[i]")
    change(
        "double u=c->home[i]+c->scale*raw;",
        "double u=c->home[i]+c->scale*raw+ax[70+i];",
    )
    change("  for(i=0;i<lag;i++)memcpy(queue[i],goal,sizeof(goal));", SETUP)
    substitute(
        "    for(k=0;k<(int)c->ticks;k++){", "      dynamics(m,d,c,goal);", QUEUE
    )
    return text


def rise_source():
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
    return code


def arena_source():
    code = rise_source()
    code = code.replace("m->nq!=35 || m->nv!=34", "m->nq!=42 || m->nv!=40").replace(
        "m->nbody!=16", "m->nbody!=17"
    )
    code = code.replace(
        "API int rollout(", (HERE / "arena.c").read_text("utf8") + "\nAPI int rollout("
    )
    code = code.replace(
        "if(g<0 || ct->efc_address<0)", "if(g<0 || g==m->ngeom-1 || ct->efc_address<0)"
    )
    code = code.replace("      step(m,d);", "      step(m,d);telemetry(m,d,force,t,k);")
    assert code.count("telemetry(m,d,force,t,k);") == 1
    return code


def cases():
    out = {"nominal": {}}
    for label, a in (("L", 0), ("R", 9)):
        leg = list(range(a, a + 5))
        for group, axes in [("Leg", leg), ("Knee", [a + 3]), ("Ankle", [a + 4])]:
            out[label + group + "Weak"] = {
                "torque": [axes, 0.8 if group == "Knee" else 0.9]
            }
            for lag in [1, 2, 4]:
                out[f"{label}{group}Lag{lag * 5}"] = {"lag": [axes, lag]}
            if group != "Ankle":
                for k in (5, 10, 20):
                    out[f"{label}{group}Warm{k}"] = {"heat": [axes, k]}
        out[label + "AnkleSlow"] = {"speed": [[a + 4], 0.8]}
        out[label + "LegGain"] = {"gain": [leg, 0.9]}
        out[label + "LegFriction"] = {"friction": [leg, 1.2]}
        out[label + "LegGap"] = {"gap": [leg, 1.3]}
        out[label + "AnkleDrop"] = {"drop": a + 4}
        out[label + "LegHot20"] = {"heat": [leg, 20], "hot": True}
        for name, j in [("Hip", a + 2), ("Knee", a + 3)]:
            for angle in [-1, 1, -3, 3]:
                out[f"{label}{name}Zero{angle:+}"] = {
                    "zero": [[j], [angle if a == 0 else -angle]]
                }
        out[label + "WornLowHot"] = {
            "torque": [leg, 0.9],
            "friction": [leg, 1.2],
            "gap": [leg, 1.3],
            "heat": [leg, 20],
            "hot": True,
            "power": "lowSag",
        }
    for angle in [-1, 1, -3, 3]:
        for idx, label in [("zero", "Mount"), ("bias", "Read")]:
            out[f"ankle{label}{angle:+}"] = {idx: [[4, 13], [angle, -angle]]}
        out[f"ankleParallel{angle:+}"] = {"zero": [[4, 13], [angle, angle]]}
    for power in [
        "high",
        "low",
        "ramp",
        "sag",
        "lowSag",
        "lowFloor",
        "rampFloor",
        "lowSagFloor",
        "severe",
        "lowClamp",
        "rampClamp",
        "highLoad",
    ]:
        out[power] = {"power": power}
    for k in (5, 10, 20):
        out[f"warm{k}"] = {"heat": [list(range(14)), k]}
        out[f"timed{k}"] = {"heat": [list(range(14)), k], "timed": True}
    out["hot20"] = {"heat": [list(range(14)), 20], "hot": True}
    for field in ["torque", "speed", "gain", "lag", "gap", "friction", "mix"]:
        out["joint_" + field] = {"field": field}
    out["jitter"] = {"jitter": True}
    out["mixedFault"] = {
        "jitter": True,
        "field": "mix",
        "power": "rampFloor",
        "heat": [list(range(14)), 10],
        "drop": 4,
    }
    return out


POWER = {
    "highLoad": (7.86, 0.12, 7.0, 0.0),
    "lowClamp": (7.04, 0.12, 7.0, 0.0),
    "rampClamp": (7.86, 0.12, 7.0, 90.0),
    "high": (7.86, 0.0, 7.0, 0.0),
    "low": (7.04, 0.0, 7.0, 0.0),
    "ramp": (7.86, 0.0, 7.0, 90.0),
    "sag": (7.86, 0.48, 7.0, 0.0),
    "lowSag": (7.04, 0.48, 7.0, 0.0),
    "lowFloor": (7.04, 0.12, 6.4, 0.0),
    "rampFloor": (7.86, 0.12, 6.4, 90.0),
    "lowSagFloor": (7.04, 0.48, 6.4, 0.0),
    "severe": (7.04, 0.48, 6.8, 0.0),
}


def configure(s, seed, p, n):
    s.reset(seed, seed % 4)
    c = s.c
    ax = np.zeros((6, 14))
    ax[:3] = 1.0
    model = np.array([0.0, 7.04, 7.0, 0.0, 0.0, 0.0, 0.0, 0.135])
    faults = np.zeros((n, 14))
    health = np.zeros((n, 32))
    for j, label in enumerate(["torque", "speed", "gain", "lag"]):
        if label in p:
            idx, value = p[label]
            ax[j, idx] = value
    if "friction" in p:
        idx, value = p["friction"]
        for i in idx:
            c.fr[i] *= value
    if "gap" in p:
        idx, value = p["gap"]
        s.m.jnt_range[2::2][idx] *= value
    if "zero" in p:
        idx, value = p["zero"]
        ax[5, idx] = np.deg2rad(value)
    if "bias" in p:
        idx, value = p["bias"]
        for j, v in zip(idx, value, strict=True):
            c.bias[j] -= np.deg2rad(v)
    if "power" in p:
        c.voltage, c.drop, model[2], model[0] = POWER[p["power"]]
    if "heat" in p:
        idx, value = p["heat"]
        ax[4, idx] = 0.01 * value
        model[4] = 40.0
        model[6] = float(p.get("hot", False))
        if p.get("timed"):
            model[4] = 1e20
            model[5] = 60.0
    if "jitter" in p:
        r = np.random.default_rng([seed, 9881])
        faults[:] = r.choice([0, 1, 2], size=(n, 1), p=[0.90, 0.08, 0.02])
    if "drop" in p:
        r = np.random.default_rng([seed, 9882])
        faults[r.uniform(size=n) < 0.03, p["drop"]] = -1
    field = p.get("field")
    if field:
        for j, k in enumerate(["torque", "speed", "gain", "lag", "friction", "gap"]):
            if field not in (k, "mix"):
                continue
            r = np.random.default_rng([seed, 9883 + j])
            if j < 3:
                ax[j] = r.uniform(0.9, 1.1, 14)
            elif j == 3:
                ax[3] = r.integers(-1, 3, 14)
            elif j == 4:
                c.fr[:] = np.array(c.fr) * r.uniform(0.8, 1.2, 14)
            else:
                s.m.jnt_range[2::2] *= r.uniform(0.7, 1.3, (14, 1))
    if "gap" in p or field in ["gap", "mix"]:
        s.w.reset(Case())
        s.d = s.w.d
    s.bind(ax, model, faults, health)
    return health


class Bench(Recorded):
    def bind(self, ax, model, faults, health):
        for a in (ax, model, faults, health):
            assert a.flags.c_contiguous and a.dtype.name == "float64"
        assert (
            ax.shape == (6, 14)
            and model.shape == (8,)
            and faults.shape[1] == 14
            and health.shape == (len(faults), 32)
        )
        self.attached = (ax, model, faults, health)
        self.lib.attach(*(x.ctypes.data for x in self.attached))


class Rise(Bench):
    def __init__(self, physics):
        Sim.__init__(self, physics, compile_text("rise", rise_source(), True), shared_library())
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


class Arena(Recorded):
    def __init__(self, physics, ref):
        self.ref = ref
        Sim.__init__(self, physics, compile_text("arena", arena_source(), True), shared_library())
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


def streak(x):
    bounds = np.diff(np.r_[False, x, False].astype(int))
    start = np.where(bounds == 1)[0]
    end = np.where(bounds == -1)[0]
    return int((end - start).max(initial=0))


def metrics(sim, name, y, h):
    tr = sim.trace[: len(y)]
    n = DURATION[name]
    tilt, yaw = angles(y)
    j = min(50 + n, len(y))
    bad = int(np.bitwise_or.reduce(y[:, 15].astype(int)))
    if len(y) < 50 or len(y) < n + 150:
        return {
            "success": False,
            "hard": ["truncated"],
            "errors": [],
            "ticks": len(y),
            "mask": bad,
        }
    reasons = []
    hard = []
    if bad & 1:
        hard.append("limit")
    if bad & 30:
        hard.append("solver")
    if name != "roulade" and tilt.max() > (95 if name == "ground_pick" else 45):
        hard.append("fall")
    if name not in ["ground_pick", "sitstand", "roulade"] and tr[:, 14].max() > 0.2:
        hard.append("support")
    drift = float(np.linalg.norm(y[-25:, :2] - y[-26, :2], axis=1).max())
    if (
        tilt[-25:].max() >= 8
        or not (y[-25:, 7:9] >= 0.2).all()
        or tr[-25:, 14].max() >= 0.2
        or drift > 0.015
    ):
        reasons.append("balance")
    z0 = float(y[35:50, 2].mean())
    depth = z0 - y[:, 2]
    pitch = np.degrees(np.unwrap(np.arctan2(-tr[:, 23], tr[:, 24])))
    e = {}
    if name in ("sitstand", "crouch"):
        e["depth"] = float(depth[50:j].max())
        e["sustained"] = streak(depth[50:j] >= 0.025)
        if name == "sitstand":
            e["seat"] = float(depth[125:150].min())
            e["seat_tilt"] = float(tilt[125:150].max())
            if e["seat"] < 0.035 or e["seat_tilt"] >= 35:
                reasons.append("seat")
        elif e["sustained"] < 25:
            reasons.append("shallow")
        if abs(y[-20:, 2].mean() - z0) > 0.012:
            reasons.append("height")
    elif name == "idle_chest":
        a = pitch[50:j] - np.mean(pitch[50:j])
        e["range"] = float(np.ptp(a))
        e["cycles"] = int(((a[:-1] <= 0) & (a[1:] > 0)).sum())
        if e["range"] < 6 or e["cycles"] < 2 or np.any(y[50:j, 7:9] < 0.2):
            reasons.append("chest")
    elif name == "ground_pick":
        dx = tr[:, 6] - y[:, 0]
        d = np.hypot(np.maximum(tr[:, 8] - 0.045, 0), np.maximum(0.055 - dx, 0))
        k = int(np.argmin(d[50:j])) + 50
        e.update(
            beak_z=float(tr[k, 8]), forward=float(dx[k]), miss=float(d[k]), grasp=None
        )
        if d[k] > 0:
            reasons.append("reach")
    elif name.startswith("kick"):
        side = int(name == "kick_right")
        contact = tr[:, 9 + side] > 0.002
        v = np.linalg.norm(tr[:, 3:5], axis=1)
        k = int(np.argmax(v))
        a = float(np.degrees(np.arctan2(tr[k, 4], tr[k, 3])))
        e.update(
            hit=bool(contact.any()),
            speed=float(v[k]),
            direction=a,
            travel=float(tr[-1, 0] - tr[0, 0]),
            other=float(tr[:, 10 - side].max()),
            ball0=tr[0, :2].tolist(),
            contact_tick=int(np.argmax(contact)) if contact.any() else None,
        )
        if not e["hit"] or e["contact_tick"] < 50 or e["contact_tick"] > k:
            reasons.append("contact")
        if e["speed"] < 0.30 or e["travel"] < 0.12:
            reasons.append("weak")
        if abs(a) > 30:
            reasons.append("direction")
    elif name == "hop_stable":
        free = (tr[:, 15] == 0) & (np.arange(len(y)) >= 50)
        feet = tr[:, 17:19].min(1)
        e.update(
            air=streak(free),
            clearance=float(feet[free].max(initial=0)),
            rise=float(y[50:, 2].max() - z0),
        )
        if e["air"] < 2 or e["clearance"] < 0.005 or e["rise"] < 0.01:
            reasons.append("flight")
    elif name == "roulade":
        e.update(
            roll=float(pitch[-1] - pitch[49]),
            inverted=bool(tilt.max() > 150),
            gyro=float(np.degrees(tr[50:, 26].sum() * 0.02)),
        )
        if e["roll"] < 330 or not e["inverted"] or e["gyro"] < 290:
            reasons.append("roll")
    return {
        "success": not (hard or reasons),
        "hard": hard,
        "errors": reasons,
        "ticks": len(y),
        "tilt": float(tilt.max()),
        "end_tilt": float(tilt[-25:].max()),
        "drift": drift,
        "slip": float(sliding(y)),
        "yaw": float(np.degrees(yaw[-1] - yaw[49])),
        "body_force": float(tr[:, 14].max()),
        "foot_force": float(tr[:, 12:14].max()),
        "joint_speed": float(tr[:, 16].max()),
        "rms": float(np.sqrt(h[:, 18:].mean(0)).max()),
        "jump": float(abs(np.diff(y[:, 64:78], axis=0)).max()),
        "excess": float(abs(y[:, 64:78] - y[:, 78:92]).max()),
        "over": int(np.count_nonzero(y[:, 15].astype(int) & 1)),
        "effect": e,
    }


def more(s, name, y, r):
    if "effect" not in r:
        return r
    a = s.trace
    e = r["effect"]
    if name == "sitstand":
        e["loaded"] = int(np.count_nonzero(a[125:150, 14] > 0.2))
        e["force_seat"] = float(np.median(a[125:150, 14]))
        e["feet_seat"] = float(y[125:150, 7:9].sum(1).mean())
    if name == "ground_pick":
        e["reach_ticks"] = streak(
            (a[50:190, 8] <= 0.045) & (a[50:190, 6] - y[50:190, 0] >= 0.055)
        )
        e["min_z"] = float(a[50:190, 8].min())
        e["support"] = int(np.count_nonzero(a[50:190, 14] > 0.2))
    if name == "hop_stable":
        unweighted = np.max(a[50:, 12:15], axis=1) == 0
        e["no_force"] = streak(unweighted)
        e["simultaneous"] = float(a[50:, 17:19].min(1)[unweighted].max(initial=0))
    return r


def events(y, name, j):
    th = angles(y)[0]
    phases = [
        ("before", 0, 50),
        ("skill", 50, j),
        ("switch", j, j + 1),
        ("after", j + 1, len(y)),
    ]
    delta = np.abs(y[:, 64:78] - y[:, 78:92])
    e = {}
    for k in range(14):
        d = delta[:, k]
        b = d > 1e-7
        if b.any():
            e[str(k)] = [
                float(d.max()),
                int(b.sum()),
                int(b.argmax()),
                streak(b),
            ]
    r = {
        "j": j,
        "violations": e,
        "phase_peak": {k: float(th[l:h].max(initial=0)) for k, l, h in phases},
    }
    for deg in (10, 30, 45):
        idx = np.flatnonzero(th > deg)
        t = int(idx[0]) if len(idx) else None
        r["t" + str(deg)] = t
        r["p" + str(deg)] = next(
            (k for k, l, h in phases if t is not None and l <= t < h), None
        )
    for k, i in (("in", 50), ("out", j)):
        if len(y) > i:
            r[k] = {
                "omega": y[i, 16:19].tolist(),
                "prior_raw": y[i - 1, 50:64].tolist(),
                "step": float(np.max(abs(y[i, 64:78] - y[i - 1, 64:78]))),
                "tilt": float(th[i]),
            }
    return r


def seated(sim, pre, actor, seed, world):
    starter, a = pre
    fn, p, mode = actor
    fn = ct.cast(fn, Controller)
    timecode = 0

    @Controller
    def step(ptr, s, o, u):
        nonlocal timecode
        timecode += 1
        if timecode <= 150:
            return starter(a.ctypes.data, s, o, u)
        if timecode == 151:
            ct.memset(s, 0, 4096 * 8)
            if mode != "package":
                ct.cast(s, ct.POINTER(ct.c_double))[100] = 150.0
        return fn(ptr, s, o, u)

    x, _h = sim.prepare(seed, "sitstand", world)
    y = sim.run(step, x, p)
    signature = hashlib.sha256(y[:150].tobytes()).hexdigest()
    if len(y) < 350:
        return {
            "prefix": signature,
            "eligible": False,
            "success": False,
            "errors": ["truncated"],
            "hard": ["solver"],
        }
    tr = sim.trace
    th = angles(y)[0]
    depth = float(y[35:50, 2].mean() - y[125:150, 2].max())
    support = int(np.count_nonzero(tr[125:150, 14] > 0.2))
    start = int(np.bitwise_or.reduce(y[:150, 15].astype(int)))
    valid = bool(
        start == 0
        and support >= 20
        and depth >= 0.035
        and th[125:150].max() < 35.0
        and th[:150].max() <= 45
    )
    bad = int(np.bitwise_or.reduce(y[150:, 15].astype(int)))
    hard = []
    if bad & 1:
        hard.append("limit")
    if bad & 30:
        hard.append("solver")
    if th[150:].max() > 45:
        hard.append("fall")
    if mode == "package" and sim.state[950]:
        hard.append("lockout")
    drift = float(np.linalg.norm(y[-25:, :2] - y[-26, :2], axis=1).max())
    errors = []
    if (
        drift > 0.015
        or th[-25:].max() >= 8
        or y[-25:, 7:9].min() < 0.2
        or tr[-25:, 14].max() >= 0.2
    ):
        errors.append("balance")
    if abs(y[-20:, 2].mean() - y[35:50, 2].mean()) > 0.012:
        errors.append("height")
    if not valid:
        errors.append("initial")
    return {
        "prefix": signature,
        "eligible": valid,
        "success": not (hard or errors),
        "hard": hard,
        "errors": errors,
        "depth": depth,
        "loaded": support,
        "tilt": float(th[150:].max()),
        "drift": drift,
        "jump": float(np.abs(np.diff(y[149:, 64:78], axis=0)).max()),
        "force": float(tr[150:, 12:15].max()),
        "over": int(np.count_nonzero(y[150:, 15].astype(int) & 1)),
    }


def assess(y, h, s):
    tilt, _ = angles(y)
    states = s[512 : 512 + len(y)]
    status = s[1024 : 1024 + len(y)]
    support = ((y[:, 7:9] >= 0.2).all(1)) & (y[:, 94] < 0.2)
    drift = float(
        np.linalg.norm(y[-50:, :2] - y[max(0, len(y) - 51), :2], axis=1).max()
    )
    mask = int(np.bitwise_or.reduce(y[:, 15].astype(int)))
    first = {
        str(int(k)): int(np.flatnonzero(states == k)[0]) for k in np.unique(states)
    }
    win = bool(
        len(y) == 500
        and not mask
        and tilt[-50:].max() < 8
        and support[-50:].all()
        and drift < 0.015
    )
    return {
        "success": win,
        "phase": int(s[0]),
        "reason": int(s[9]),
        "started": int(s[2]),
        "phase_ticks": first,
        "held": int((status > 0).sum()),
        "mask": mask,
        "n": len(y),
        "end_tilt": float(tilt[-50:].max()),
        "drift": drift,
        "double": float(support[-50:].mean()),
        "peak_speed": float(y[:, 95].max()),
        "body_force": float(y[:, 94].max()),
        "foot_force": float(y[:, 7:9].max()),
        "rms": float(np.sqrt(h[: len(y), 18:].mean(0)).max()),
        "jump": float(np.abs(np.diff(y[:, 64:78], axis=0)).max(initial=0)),
    }


def finish(a, name, y, r):
    label = "code"
    if label == "code" and a.state[950] > 0:
        r["hard"].append("lockout")
        r["success"] = False
        r.update(reason=int(a.state[9]), at=int(a.state[950]) - 1)
    if label == "code":
        r["finished"] = bool(a.state[902])
        if not r["finished"] and "lockout" not in r["hard"]:
            r["errors"].append("unfinished")
            r["success"] = False
    r.update(events(y, name, 50 + DURATION[name]))


def recover(sim, fn, packet, i, side, world, mode):
    key = "code"
    dyn = mode.startswith("push")
    x, h = sim.pose(i, "up" if dyn else side, 500, world, settled=mode != "lift")
    flags = packet[-500:]
    flags.fill(127.0)
    if dyn:
        scale = float(mode[4:])
        vec = {"front": [1, 0], "back": [-1, 0], "left": [0, 1], "right": [0, -1]}[
            side
        ]
        x[40:46, 7:9] = np.array(vec) * scale
        flags[:75] = 31.0
    elif mode == "block":
        flags[:] = 63.0
    elif mode == "release":
        flags[:90] = 63.0
    elif mode == "missing":
        flags[37] = 125.0
    elif mode == "interrupted":
        flags[75] = 63.0
    elif mode == "stale":
        flags[0] = 126.0
    elif mode == "write":
        flags[77] = 119.0
    elif mode == "checksum":
        flags[55] = 123.0
    elif mode == "deadline":
        flags[45] = 111.0
    y = sim.run(fn, x, packet)
    state = sim.state.copy()
    state[512:1536] = state[2048:3072]
    r = assess(y, h, state)
    tilt, _ = angles(y)
    fell = np.flatnonzero(tilt > 45)
    first = int(fell[0]) if len(fell) else None
    eligible = np.flatnonzero(state[512 : 512 + len(y)] == 1)
    detect = int(eligible[0]) if len(eligible) else None
    r["confirmed"] = r["success"] and r["phase"] == 6
    r.update(
        key=key,
        seed=i,
        side=side,
        mode=mode,
        world=world,
        tilt45=first,
        detect=detect,
        peak_tilt=float(tilt.max()),
        lock_tick=r["phase_ticks"].get("7"),
    )
    return r
