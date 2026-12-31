"""Flat-ground CPU approximation of the training physics, no hardware IO.

M6 equations adapted from local rua/pitch.py and Rhoban BAM 62bd8ce.
See third_party/BAM-LICENSE.txt and docs/references.md.
"""

from collections import deque
from dataclasses import dataclass

import mujoco as mj
import numpy as np

from .assets import LOCAL

MOTOR = slice(6, 34, 2)
PASSIVE = slice(7, 34, 2)


@dataclass(frozen=True)
class Case:
    seed: int = 0
    lag: int = 4
    voltage: float = 7.7
    drop: float = 0.1
    friction: float = 1.0
    noise: bool = False
    imu_lag: int = 0


def dev_case(seed):
    rng = np.random.default_rng(seed)
    return Case(
        seed,
        int(rng.integers(3, 7)),
        rng.uniform(7.4, 8),
        rng.uniform(0, 0.2),
        rng.uniform(0.7, 1.3),
        True,
        int(rng.integers(2)),
    )


class World:
    def __init__(self, c):
        self.home = np.array(c["runtime_home_rad"])
        spec = c["training_physics"]["actuators"][0]
        self.p = p = spec["parameter_file"]["data"]
        self.kp = spec["kp_fw"]
        self.m = m = mj.MjModel.from_xml_path(
            str(LOCAL / "robot/scene_walk_backlash.xml")
        )
        order = c["runtime_joint_order"]
        if (m.nq, m.nv, m.nu) != (35, 34, 14) or [
            m.joint(i).name for i in m.actuator_trnid[:, 0]
        ] != order:
            raise ValueError("incompatible robot")
        for i, name in enumerate(order):
            if (
                m.joint(2 * i + 1).name != name
                or m.joint(2 * i + 2).name != f"passive_{name}_backlash"
            ):
                raise ValueError(name)
        ranges = {
            j["name"]: [j["min_rad"], j["max_rad"]]
            for j in c["hardware_calibration"]["data"]["joints"]
        }
        self.low, self.high = np.array([ranges[n] for n in order]).T
        for ref in c["model"]["bodies"]:
            b = m.body(ref["name"])
            b.mass[0] = ref["mass_kg"]
            b.inertia[:] = ref["inertia"]
            b.ipos[:] = ref["ipos"]
            b.iquat[:] = ref["iquat"]
        if not np.isclose(m.body_mass.sum(), 0.82):
            raise ValueError("mass")
        m.opt.timestep = 0.005
        m.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
        m.opt.iterations = 30
        m.opt.ls_iterations = 50
        m.opt.cone = mj.mjtCone.mjCONE_PYRAMIDAL
        m.opt.impratio = 1.0
        m.actuator_gainprm[:, 0] = 1
        m.actuator_biasprm[:] = 0
        m.actuator_forcelimited[:] = 0
        m.actuator_ctrllimited[:] = 0
        m.dof_armature[MOTOR] = p["armature"]
        m.dof_damping[MOTOR] = p["friction_viscous"]
        m.dof_solref[MOTOR] = [-50000, -200]
        m.dof_solimp[MOTOR] = [0.99, 0.9999, 0.001, 0.5, 2]
        self.feet = [m.geom(side + "_foot_collision").id for side in ("left", "right")]
        self.floor = m.geom("floor").id
        for i in range(m.ngeom):
            if m.geom(i).name.endswith("_collision"):
                m.geom_condim[i] = 3 if i in self.feet else 1
        m.geom_priority[self.feet] = 1

    def reset(self, case):
        self.case = case
        self.rng = np.random.default_rng([case.seed, 1910])
        self.bias = self.rng.uniform(-0.015, 0.015, 14) if case.noise else np.zeros(14)
        self.prev_sensors = None
        m = self.m
        self.d = d = mj.MjData(m)
        m.geom_friction[self.feet, 0] = case.friction
        m.dof_frictionloss[MOTOR] = self.p["friction_base"]
        mj.mj_setConst(m, d)
        mj.mj_resetData(m, d)
        d.qpos[:7] = [0, 0, 0.12, 1, 0, 0, 0]
        d.qpos[7::2] = self.home
        self.queue = deque([self.home] * case.lag)
        self.goal = self.home.copy()
        mj.mj_forward(m, d)

    def angles(self):
        return self.d.qpos[7::2] + self.d.qpos[8::2]

    def sense(self):
        d = self.d
        s = np.concatenate(
            [
                d.qvel[3:6],
                -d.xmat[1, 6:9],
                self.angles() - self.home + self.bias,
                d.qvel[MOTOR] + d.qvel[PASSIVE],
            ]
        )
        if self.case.noise:
            s += self.rng.uniform(-1, 1, 34) * np.repeat(
                [0.03, 0.01, 0.001, 0.25], [3, 3, 14, 14]
            )
        prev, self.prev_sensors = self.prev_sensors, s.copy()
        if prev is not None:
            if self.case.imu_lag:
                s[:6] = prev[:6]
            if self.case.noise:
                s[20:] = prev[20:]
        return s

    def friction(self, v):
        d, p = self.d, self.p
        motor = d.qfrc_actuator[MOTOR]
        load = d.qfrc_constraint[MOTOR] - d.qfrc_bias[MOTOR]
        # Remove the previous solver's joint friction from the external load.
        rows = d.efc_type == mj.mjtConstraint.mjCNSTR_FRICTION_DOF
        ids = d.efc_id[rows]
        keep = (ids >= 6) & (ids < 34) & (ids % 2 == 0)
        load[(ids[keep] - 6) // 2] -= d.efc_force[rows][keep]

        def coupling(suffix):
            return abs(
                load * p["load_friction_external" + suffix]
                - motor * p["load_friction_motor" + suffix]
            )

        quad = np.where(
            abs(motor) > abs(load),
            p["load_friction_external_quad"] * load**2,
            p["load_friction_motor_quad"] * motor**2,
        )
        decay = np.exp(-((abs(v) / p["dtheta_stribeck"]) ** p["alpha"]))
        return (
            p["friction_base"]
            + coupling("")
            + decay * (p["friction_stribeck"] + coupling("_stribeck") + quad)
        )

    def advance(self, target):
        d, m, p, c = self.d, self.m, self.p, self.case
        limit = p["max_velocity"] * m.opt.timestep
        for _ in range(4):
            self.queue.append(target)
            self.goal += np.clip(self.queue.popleft() - self.goal, -limit, limit)
            pwm = np.clip(
                (self.goal - d.qpos[7::2] - d.qpos[8::2])
                * self.kp
                * 0.166
                * p["error_gain_ratio"],
                -0.97,
                0.97,
            )
            vin = max(7.0, c.voltage - c.drop * abs(d.ctrl).sum())
            v = d.qvel[MOTOR]
            m.dof_frictionloss[MOTOR] = self.friction(v)
            d.ctrl[:] = p["kt"] * (vin * pwm - p["kt"] * v) / p["R"]
            mj.mj_step(m, d)
        if d.warning.number.any() or not np.isfinite(d.qpos).all():
            raise FloatingPointError("MuJoCo warning or invalid state")
