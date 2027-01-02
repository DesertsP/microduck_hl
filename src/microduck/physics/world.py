"""Flat-ground MuJoCo + M6 Stribeck/load-coupled actuator physics model.

M6 friction equations follow Rhoban BAM (62bd8ce); see ``third_party/BAM-LICENSE.txt``.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import mujoco as mj
import numpy as np

from ..paths import SIM_ROOT
from .contract import SIM_DT, SUBSTEPS, load_physics_spec

MOTOR_SLICE = slice(6, 34, 2)
PASSIVE_SLICE = slice(7, 34, 2)


@dataclass(frozen=True)
class SimCase:
    """Domain-randomized physical episode parameters."""

    seed: int = 0
    lag: int = 4
    voltage: float = 7.7
    drop: float = 0.1
    friction: float = 1.0
    noise: bool = False
    imu_lag: int = 0


def dev_case(seed: int) -> SimCase:
    """Deterministic development domain-randomization generator."""
    rng = np.random.default_rng(seed)
    return SimCase(
        seed=seed,
        lag=int(rng.integers(3, 7)),
        voltage=float(rng.uniform(7.4, 8.0)),
        drop=float(rng.uniform(0.0, 0.2)),
        friction=float(rng.uniform(0.7, 1.3)),
        noise=True,
        imu_lag=int(rng.integers(2)),
    )


class MicroduckWorld:
    """CPU MuJoCo simulation of the 820 g Microduck with backlash and M6 servo dynamics."""

    def __init__(
        self,
        physics: dict[str, Any] | None = None,
        *,
        scene_xml: Path | None = None,
    ) -> None:
        spec_root = physics if physics is not None else load_physics_spec()
        self.home = np.array(spec_root["runtime_home_rad"], dtype=float)
        actuator_spec = spec_root["training_physics"]["actuators"][0]
        self.p: dict[str, float] = actuator_spec["parameter_file"]["data"]
        self.kp: float = float(actuator_spec["kp_fw"])

        xml_path = scene_xml or (SIM_ROOT / "robot" / "scene_walk_backlash.xml")
        self.m = m = mj.MjModel.from_xml_path(str(xml_path))

        order = spec_root["runtime_joint_order"]
        if (m.nq, m.nv, m.nu) != (35, 34, 14) or [
            m.joint(i).name for i in m.actuator_trnid[:, 0]
        ] != order:
            raise ValueError("Incompatible MuJoCo robot model")
        for i, name in enumerate(order):
            if (
                m.joint(2 * i + 1).name != name
                or m.joint(2 * i + 2).name != f"passive_{name}_backlash"
            ):
                raise ValueError(f"Unexpected joint ordering at {name}")

        ranges = {
            j["name"]: [j["min_rad"], j["max_rad"]]
            for j in spec_root["hardware_calibration"]["data"]["joints"]
        }
        self.low, self.high = np.array([ranges[n] for n in order], dtype=float).T

        for ref in spec_root["model"]["bodies"]:
            body = m.body(ref["name"])
            body.mass[0] = ref["mass_kg"]
            body.inertia[:] = ref["inertia"]
            body.ipos[:] = ref["ipos"]
            body.iquat[:] = ref["iquat"]
        if not np.isclose(m.body_mass.sum(), 0.82):
            raise ValueError("Total calibrated mass must equal 0.82 kg")

        m.opt.timestep = SIM_DT
        m.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
        m.opt.iterations = 30
        m.opt.ls_iterations = 50
        m.opt.cone = mj.mjtCone.mjCONE_PYRAMIDAL
        m.opt.impratio = 1.0
        m.actuator_gainprm[:, 0] = 1
        m.actuator_biasprm[:] = 0
        m.actuator_forcelimited[:] = 0
        m.actuator_ctrllimited[:] = 0
        m.dof_armature[MOTOR_SLICE] = self.p["armature"]
        m.dof_damping[MOTOR_SLICE] = self.p["friction_viscous"]
        m.dof_solref[MOTOR_SLICE] = [-50000, -200]
        m.dof_solimp[MOTOR_SLICE] = [0.99, 0.9999, 0.001, 0.5, 2]

        self.feet = [m.geom(f"{side}_foot_collision").id for side in ("left", "right")]
        self.floor = m.geom("floor").id
        for i in range(m.ngeom):
            if m.geom(i).name.endswith("_collision"):
                m.geom_condim[i] = 3 if i in self.feet else 1
        m.geom_priority[self.feet] = 1

        self.case: SimCase = SimCase()
        self.rng: np.random.Generator = np.random.default_rng([0, 1910])
        self.bias: np.ndarray = np.zeros(14, dtype=float)
        self.prev_sensors: np.ndarray | None = None
        self.d: mj.MjData = mj.MjData(m)
        self.queue: deque[np.ndarray] = deque([self.home.copy()] * 4)
        self.goal: np.ndarray = self.home.copy()

    def reset(self, case: SimCase | None = None) -> None:
        self.case = case or SimCase()
        self.rng = np.random.default_rng([self.case.seed, 1910])
        self.bias = (
            self.rng.uniform(-0.015, 0.015, 14) if self.case.noise else np.zeros(14, dtype=float)
        )
        self.prev_sensors = None
        m = self.m
        self.d = d = mj.MjData(m)
        m.geom_friction[self.feet, 0] = self.case.friction
        m.dof_frictionloss[MOTOR_SLICE] = self.p["friction_base"]
        mj.mj_setConst(m, d)
        mj.mj_resetData(m, d)
        d.qpos[:7] = [0.0, 0.0, 0.12, 1.0, 0.0, 0.0, 0.0]
        d.qpos[7::2] = self.home
        self.queue = deque([self.home.copy()] * self.case.lag)
        self.goal = self.home.copy()
        mj.mj_forward(m, d)

    def angles(self) -> np.ndarray:
        return self.d.qpos[7::2] + self.d.qpos[8::2]

    def sense(self) -> np.ndarray:
        d = self.d
        s = np.concatenate(
            [
                d.qvel[3:6],
                -d.xmat[1, 6:9],
                self.angles() - self.home + self.bias,
                d.qvel[MOTOR_SLICE] + d.qvel[PASSIVE_SLICE],
            ]
        )
        if self.case.noise:
            s += self.rng.uniform(-1.0, 1.0, 34) * np.repeat(
                [0.03, 0.01, 0.001, 0.25], [3, 3, 14, 14]
            )
        prev, self.prev_sensors = self.prev_sensors, s.copy()
        if prev is not None:
            if self.case.imu_lag:
                s[:6] = prev[:6]
            if self.case.noise:
                s[20:] = prev[20:]
        return s

    def friction(self, velocity: np.ndarray) -> np.ndarray:
        d, p = self.d, self.p
        motor = d.qfrc_actuator[MOTOR_SLICE]
        load = d.qfrc_constraint[MOTOR_SLICE] - d.qfrc_bias[MOTOR_SLICE]
        rows = d.efc_type == mj.mjtConstraint.mjCNSTR_FRICTION_DOF
        ids = d.efc_id[rows]
        keep = (ids >= 6) & (ids < 34) & (ids % 2 == 0)
        load[(ids[keep] - 6) // 2] -= d.efc_force[rows][keep]

        def coupling(suffix: str) -> np.ndarray:
            return np.abs(
                load * p["load_friction_external" + suffix]
                - motor * p["load_friction_motor" + suffix]
            )

        quad = np.where(
            np.abs(motor) > np.abs(load),
            p["load_friction_external_quad"] * load**2,
            p["load_friction_motor_quad"] * motor**2,
        )
        decay = np.exp(-((np.abs(velocity) / p["dtheta_stribeck"]) ** p["alpha"]))
        return (
            p["friction_base"]
            + coupling("")
            + decay * (p["friction_stribeck"] + coupling("_stribeck") + quad)
        )

    def advance(self, target: np.ndarray) -> None:
        d, m, p, c = self.d, self.m, self.p, self.case
        limit = p.get("max_velocity", 100.0) * m.opt.timestep
        for _ in range(SUBSTEPS):
            self.queue.append(np.asarray(target, dtype=float))
            self.goal += np.clip(self.queue.popleft() - self.goal, -limit, limit)
            pwm = np.clip(
                (self.goal - d.qpos[7::2] - d.qpos[8::2])
                * self.kp
                * 0.166
                * p["error_gain_ratio"],
                -0.97,
                0.97,
            )
            vin = max(7.0, c.voltage - c.drop * float(np.abs(d.ctrl).sum()))
            v = d.qvel[MOTOR_SLICE]
            m.dof_frictionloss[MOTOR_SLICE] = self.friction(v)
            d.ctrl[:] = p["kt"] * (vin * pwm - p["kt"] * v) / p["R"]
            mj.mj_step(m, d)
        if d.warning.number.any() or not np.isfinite(d.qpos).all():
            raise FloatingPointError("MuJoCo warning or invalid state")

    def foot_normal_forces(self) -> np.ndarray:
        """Compute left/right normal ground reaction forces (N)."""
        values = np.zeros(2, dtype=float)
        force = np.zeros(6, dtype=float)
        for i, contact in enumerate(self.d.contact):
            a, b = int(contact.geom[0]), int(contact.geom[1])
            if self.floor not in (a, b):
                continue
            foot = a if b == self.floor else b
            if foot in self.feet:
                if abs(float(contact.friction[0]) - self.case.friction) > 1.0e-6:
                    raise ValueError("Foot friction mismatch")
                mj.mj_contactForce(self.m, self.d, i, force)
                values[self.feet.index(foot)] += force[0]
        return values
