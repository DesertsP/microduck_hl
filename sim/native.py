"""Integrity checks and isolated CPU builds backed by ``microduck`` core modules."""

from __future__ import annotations

import ctypes as ct
import platform  # noqa: F401 - kept for callers inspecting host platform via sim.native
import sys
from pathlib import Path

import mujoco as mj  # noqa: F401 - kept for callers inspecting MuJoCo version via sim.native
import numpy as np

from microduck.compiler import (
    compile_file,
    compile_source,
    load_library,
    mujoco_shared_library,
)
from microduck.integrity import PHYSICS_SHA256 as PHYSICS  # noqa: F401
from microduck.integrity import verify_file_sha256 as checked
from microduck.integrity import verify_sim_assets as verify
from microduck.paths import ENGINE_CSRC_ROOT, NIGHT01_POLICY_ROOT, REPO_ROOT, SIM_ROOT
from microduck.sim_engine.core import Sim, callback

HERE = SIM_ROOT
ROOT = REPO_ROOT
PKG = NIGHT01_POLICY_ROOT
ENGINE = ENGINE_CSRC_ROOT / "engine.c"


def shared_library() -> Path:
    return mujoco_shared_library()


def build(src: Path, headers_needed: bool = False) -> Path:
    return compile_file(
        Path(src),
        mujoco_headers=headers_needed or Path(src).resolve() == ENGINE.resolve(),
        cache_dir=HERE / ".build",
    )


def compile_text(name: str, code: str, headers_needed: bool = False) -> Path:
    return compile_source(
        name,
        code,
        mujoco_headers=headers_needed,
        cache_dir=HERE / ".build",
    )


class Runtime:
    def __init__(self, model: Path | None = None) -> None:
        if sys.byteorder != "little" or ct.sizeof(ct.c_void_p) != 8:
            raise RuntimeError("Requires a 64-bit little-endian Python")
        physics, self.manifest, assets = verify()
        self.physics = physics
        self.actions = None
        self.sim = Sim(physics, build(ENGINE), shared_library())
        self.lib = load_library(build(PKG / "controller.c"))
        self.params = np.fromfile(PKG / "constants.bin", dtype="<f8")
        self.params.flags.writeable = False
        self.lib.duck_check.argtypes = (ct.c_void_p, ct.c_int)
        if (
            self.params.size != self.manifest["doubles"]
            or self.lib.duck_check(self.params.ctypes.data, self.params.size) != 1
        ):
            raise ValueError("Invalid controller constants")
        self.policies = {"code": self.lib.control}
        if model is not None:
            data = checked(model, assets["model/policy.onnx"])
            import onnxruntime as ort

            opts = ort.SessionOptions()
            opts.intra_op_num_threads = 1
            session = ort.InferenceSession(data, opts, providers=["CPUExecutionProvider"])
            nn = callback(lambda obs: session.run(["actions"], {"obs": obs[None]})[0][0])
            self.policies.update(export=nn, execution=nn)
