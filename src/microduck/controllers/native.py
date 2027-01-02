"""Typed ctypes wrapper around compiled Microduck C controllers."""

from __future__ import annotations

import ctypes as ct
from pathlib import Path

import numpy as np

from ..compiler import compile_file, load_library
from ..physics.contract import ACT_DIM, OBS_DIM

STATE_DIM = 4096
PTR = ct.c_void_p


class NativeController:
    """Safe Python interface to a compiled Microduck C policy shared library."""

    def __init__(self, library_path: Path, params: np.ndarray) -> None:
        self.library_path = library_path
        self.lib = load_library(library_path)
        self.params = np.ascontiguousarray(params, dtype="<f8")
        self.params.flags.writeable = False
        self.state = np.zeros(STATE_DIM, dtype="<f8")

        self.lib.duck_check.argtypes = (PTR, ct.c_int)
        self.lib.duck_check.restype = ct.c_int
        if self.lib.duck_check(self.params.ctypes.data, self.params.size) != 1:
            raise ValueError(f"Controller constants rejected by {library_path.name}")

        self.lib.control.argtypes = (PTR, PTR, PTR, PTR)
        self.lib.control.restype = ct.c_int
        if hasattr(self.lib, "duck_reset"):
            self.lib.duck_reset.argtypes = (PTR,)
            self.lib.duck_reset.restype = None

    @classmethod
    def from_source(
        cls,
        source_path: Path,
        constants_path: Path,
        *,
        expected_doubles: int | None = None,
    ) -> NativeController:
        params = np.fromfile(constants_path, dtype="<f8")
        if expected_doubles is not None and params.size != expected_doubles:
            raise ValueError(
                f"Expected {expected_doubles} doubles in {constants_path}, got {params.size}"
            )
        return cls(compile_file(source_path), params)

    def reset(self) -> None:
        if hasattr(self.lib, "duck_reset"):
            self.lib.duck_reset(self.state.ctypes.data)
        else:
            self.state.fill(0.0)

    def step(self, obs: np.ndarray) -> tuple[int, np.ndarray]:
        o = np.ascontiguousarray(obs, dtype="<f8")
        if o.shape != (OBS_DIM,):
            raise ValueError(f"Expected obs shape ({OBS_DIM},), got {o.shape}")
        u = np.zeros(ACT_DIM, dtype="<f8")
        rc = int(
            self.lib.control(
                self.params.ctypes.data,
                self.state.ctypes.data,
                o.ctypes.data,
                u.ctypes.data,
            )
        )
        return rc, u
