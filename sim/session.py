"""Night01 simulation session loader (replaces legacy ``sim/native.py``)."""

from __future__ import annotations

import ctypes as ct
import sys
from pathlib import Path
from typing import Any

import numpy as np

from policies.verify import NIGHT01_DIR, verify_file_sha256, verify_sim_assets

from .compiler import compile_file, load_library, mujoco_shared_library
from .paths import SIM_DIR, SIM_ENGINE_DIR
from .rollouts.walk import Sim, callback

ENGINE_SOURCE: Path = SIM_ENGINE_DIR / "engine.c"


class Night01Session:
    """Verified CPU MuJoCo session for ``policies/night01_main`` and optional ONNX baseline."""

    def __init__(self, model: Path | None = None) -> None:
        if sys.byteorder != "little" or ct.sizeof(ct.c_void_p) != 8:
            raise RuntimeError("Requires a 64-bit little-endian Python")
        physics, self.manifest, assets = verify_sim_assets()
        self.physics = physics
        self.skills: Any = None
        engine_lib = compile_file(ENGINE_SOURCE, mujoco_headers=True, cache_dir=SIM_DIR / ".build")
        self.sim = Sim(physics, engine_lib, mujoco_shared_library())
        self.lib = load_library(
            compile_file(NIGHT01_DIR / "controller.c", cache_dir=SIM_DIR / ".build")
        )
        self.params = np.fromfile(NIGHT01_DIR / "constants.bin", dtype="<f8")
        self.params.flags.writeable = False
        self.lib.duck_check.argtypes = (ct.c_void_p, ct.c_int)
        if (
            self.params.size != self.manifest["doubles"]
            or self.lib.duck_check(self.params.ctypes.data, self.params.size) != 1
        ):
            raise ValueError("Invalid controller constants")
        self.policies: dict[str, Any] = {"code": self.lib.control}
        if model is not None:
            data = verify_file_sha256(model, assets["model/policy.onnx"])
            import onnxruntime as ort

            opts = ort.SessionOptions()
            opts.intra_op_num_threads = 1
            session = ort.InferenceSession(data, opts, providers=["CPUExecutionProvider"])
            nn = callback(lambda obs: session.run(["actions"], {"obs": obs[None]})[0][0])
            self.policies.update(export=nn, execution=nn)
