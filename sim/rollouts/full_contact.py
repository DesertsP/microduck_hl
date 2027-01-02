"""Full-body contact, push disturbance, and seated-handoff MuJoCo rollout harness."""

from __future__ import annotations

import ctypes as ct
from pathlib import Path
from typing import Any

import mujoco as mj
import numpy as np

from policies.verify import (
    FUSION_V1_DIR,
    verify_file_sha256,
    verify_fusion_freeze,
    verify_g37_gains,
    verify_sim_assets,
)

from ..compiler import compile_source, load_library, mujoco_shared_library
from ..paths import SIM_DIR, SIM_ENGINE_DIR
from .terrain import contact_profile, restore_feet, terrain_engine_source
from .walk import Sim, callback, inputs

COMMANDS: dict[str, tuple[float, float, float]] = {
    "stand": (0.0, 0.0, 0.0),
    "walk": (0.20, 0.0, 0.0),
    "fast": (0.30, 0.0, 0.0),
    "back": (-0.16, 0.0, 0.0),
    "sideL": (0.0, 0.12, 0.0),
    "sideR": (0.0, -0.12, 0.0),
    "turnL": (0.13, -0.04, 1.3),
    "turnR": (0.13, 0.04, -1.3),
    "stop": (0.2, 0.0, 0.0),
}


def push_commands(
    case: tuple[int, str, str, int, int, str, float],
    length: int = 350,
) -> tuple[np.ndarray, list[tuple[int, int, tuple[float, float, float]]], int]:
    """Generate 44-column command + 3D impulse push input array for a full-contact trial."""
    seed, task, _kind, t, d, waveform, impulse = case
    x, _ = inputs(seed, length, 0.0, noise=True)
    v = COMMANDS[task]
    end = 155 if task == "stop" else 250
    x[50:end, :3] = v
    alpha = (d % 8) * np.pi / 4
    pitch = (0.0, -0.43, 0.43)[d // 8]
    axis = np.array([np.cos(alpha) * np.cos(pitch), np.sin(alpha) * np.cos(pitch), np.sin(pitch)])
    intervals = {"hit": [(0, 5)], "press": [(0, 18)], "train": [(0, 4), (10, 4), (20, 4)]}[waveform]
    denom = sum(z[1] for z in intervals) * 0.02
    for i, n in intervals:
        x[t + i : t + i + n, 7:10] = axis * impulse / denom
    return x, [(50, end, v)], t + sum(intervals[-1])


def surface_profile(seed: int, task: str, kind: str) -> np.ndarray:
    """Build the terrain contact profile matching a push/rise task."""
    edge = 0.16
    axis = "x"
    if task.startswith("side"):
        axis = "y"
        edge = 0.105
    if task == "stand":
        edge = 0.025
    if task.startswith("turn"):
        edge = 0.055
    if kind in ("enter", "exit") and task in ("back", "sideR"):
        kind = "enter" if kind == "exit" else "exit"
        edge = -edge
    return contact_profile(kind, seed=seed, axis=axis, edge=edge)


def augment_full_body_contacts(sim: Sim) -> None:
    """Enable floor-to-body shell contacts for fall, seated, and recovery rollouts."""
    spec = mj.MjSpec.from_file(str(SIM_DIR / "robot" / "scene_walk_backlash.xml"))
    for g in spec.geoms:
        if g.name == "floor":
            g.conaffinity = 5
        if g.group == 2 and g.contype == 0 and g.parent.name not in ("ankle_left", "ankle_right"):
            g.contype, g.conaffinity, g.condim, g.priority = 4, 0, 3, 1
    old = sim.m
    m = spec.compile()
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
        getattr(m, k)[:] = getattr(old, k)
    for k in ("integrator", "iterations", "ls_iterations", "cone", "impratio", "timestep"):
        setattr(m.opt, k, getattr(old.opt, k))
    m.geom_priority[sim.w.feet] = 1
    m.geom_condim[sim.w.feet] = 3
    sim.m = sim.w.m = m


def full_contact_engine_source() -> str:
    """Compose the full-body contact + 5 ms telemetry C simulation engine."""
    src = terrain_engine_source()
    inst = (SIM_ENGINE_DIR / "instrument.c").read_text(encoding="utf-8")

    def replace_once(old: str, new: str) -> None:
        nonlocal src
        if src.count(old) != 1:
            raise ValueError(f"Expected unique full-contact anchor: {old[:40]!r}")
        src = src.replace(old, new)

    replace_once("API int rollout(", inst + "\nAPI int rollout(")
    replace_once("      step(m,d);", "      step(m,d);observe_step(m,d,c,force,t*(int)c->ticks+k);")
    replace_once("if(leg<0){if(f[0]>.2)return 4;continue;}", "if(leg<0){out[94]+=f[0];continue;}")
    replace_once("o[94]=obs[48];o[95]=stop;", "o[94]=0.;o[95]=0.;")
    replace_once("if((status&~1) || (status&&early) ||", "if((status&8) ||")
    replace_once(
        "if(act(par,state,obs,o+50)){o[15]=16;return t+1;}",
        "int refused=act(par,state,obs,o+50);\n"
        "    if(refused){\n"
        "      if(!t){o[15]=16;return 1;}\n"
        "      memcpy(o+50,o-96+50,42*sizeof(double));status|=16;\n"
        "    }else{",
    )
    replace_once("    logbuf[t*4+3]=state[3800];", "    }\n    logbuf[t*4+3]=state[3800];")
    return src


def actor_profile(actor: str) -> str:
    """Execution ONNX uses filtered profile; pure C and export ONNX use unfiltered export."""
    return "execution" if actor == "execution" else "export"


class FullContactSim:
    """Full-body contact MuJoCo harness for Fusion, command-supervisor, and rise-damping runs."""

    def __init__(
        self,
        *,
        onnx_model: Path | None = None,
        walk_source: str | bytes | None = None,
    ) -> None:
        physics, manifest, assets = verify_sim_assets()
        self.physics = physics
        self.manifest = manifest
        self.params = np.fromfile(FUSION_V1_DIR / "constants.bin", dtype="<f8")
        self.params.flags.writeable = False
        self.gains = np.asarray(verify_g37_gains(), dtype="<f8")

        if walk_source is None:
            walk_bytes, _, _ = verify_fusion_freeze()
            src_payload: str | bytes = walk_bytes
        else:
            src_payload = walk_source

        self.dll = load_library(compile_source("fusion_walk_full", src_payload))
        self.dll.duck_check.argtypes = [ct.c_void_p, ct.c_int]
        if self.dll.duck_check(self.params.ctypes.data, self.params.size) != 1:
            raise ValueError("Fusion walk library rejected constants.bin")
        self.dll.tune.argtypes = [ct.c_void_p]
        self.dll.tune.restype = None
        self.dll.tune(self.gains.ctypes.data)

        self.policies: dict[str, Any] = {"base": self.dll.adaptive}
        if hasattr(self.dll, "candidate"):
            self.policies["test"] = self.dll.candidate

        if onnx_model is not None:
            data = verify_file_sha256(onnx_model, assets["model/policy.onnx"])
            import onnxruntime as ort

            opts = ort.SessionOptions()
            opts.intra_op_num_threads = 1
            session = ort.InferenceSession(data, opts, providers=["CPUExecutionProvider"])
            nn = callback(lambda obs: session.run(["actions"], {"obs": obs[None]})[0][0])
            self.policies["export"] = nn
            self.policies["execution"] = nn

        eng = compile_source(
            "full_contact_engine", full_contact_engine_source(), mujoco_headers=True
        )
        sim = Sim(physics, eng, mujoco_shared_library())
        augment_full_body_contacts(sim)
        if sim.m.body(10).name != "jaw_soft":
            raise RuntimeError("Unexpected body index 10 for jaw_soft")
        sim.lib.observe.argtypes = [ct.c_void_p]
        sim.lib.observe.restype = None
        sim.lib.set_lab.argtypes = [ct.c_void_p] * 4
        sim.lib.set_lab.restype = None
        self.sim = sim

    def simulate(
        self,
        case: tuple[int, str, str, int, int, str, float],
        actor: str = "base",
        *,
        length: int = 350,
        extra: Any = None,
        alt: bool = False,
        preview: list[np.ndarray] | None = None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, list[Any], int]:
        seed, task, kind, *_ = case
        sim = self.sim
        x, seg, off = push_commands(case, length)
        restore_feet(sim)
        c = sim.reset(seed, seed % 4, actor_profile(actor), alt=alt)
        cfg = surface_profile(seed, task, kind)
        drop = np.zeros(length)
        zero = np.zeros(14)
        aux = np.zeros((length, 4))
        if extra is not None:
            extra(x, c, drop, zero)
        sim.lib.set_lab(*(a.ctypes.data for a in (cfg, drop, zero, aux)))
        traces = np.zeros((length, int(c.ticks), 16))
        sim.lib.observe(traces.ctypes.data)
        if preview is None:
            y = sim.run(self.policies[actor], x, self.params)
        else:
            from ..render.viewer import capture

            y, poses = capture(sim, lambda: sim.run(self.policies[actor], x, self.params))
            preview.append(poses)
        if not np.isfinite(y).all() or np.any(y[:, 15].astype(int) & 8):
            raise RuntimeError(f"Solver failure on case={case}")
        if len(y) != length or not np.isfinite(traces).all():
            raise RuntimeError(f"Truncated or non-finite full-contact trace on case={case}")
        return y, traces, aux, sim.state.copy(), x, seg, off
