"""Deterministic C compilation, shared-library loader, and typed ``CPolicy`` wrapper.

Uses TinyCC (Windows, pinned SHA-256) or Zig CC (Linux/macOS) with content-hashed
artifact caching and automatic invalidation on ``policies/supervisor/*.h`` edits.
"""

from __future__ import annotations

import ctypes as ct
import hashlib
import os
import platform
import subprocess
import sys
import tempfile
from collections.abc import Mapping, Sequence
from importlib.metadata import distribution
from pathlib import Path

import mujoco as mj
import numpy as np

from policies.verify import (
    POLICIES_DIR,
    SIM_DIR,
    SUPERVISOR_DIR,
    load_night01_freeze_lock,
    verify_file_sha256,
)

DEFAULT_CACHE_DIR: Path = SIM_DIR / ".build"
STATE_DIM = 4096
OBS_DIM = 61
ACT_DIM = 14
PTR = ct.c_void_p


def mujoco_shared_library() -> Path:
    """Locate the MuJoCo shared library bundled with the active Python package."""
    folder = Path(mj.__file__).parent
    if sys.platform == "win32":
        return folder / "mujoco.dll"
    pattern = "libmujoco*.dylib" if sys.platform == "darwin" else "libmujoco.so*"
    files = {p.resolve() for p in folder.glob(pattern) if "filament" not in p.name}
    if len(files) != 1:
        raise RuntimeError(f"Expected a single MuJoCo shared library in {folder}")
    return files.pop()


def _resolve_compiler(*, verify_pinned_tcc: bool = True) -> tuple[Path, list[str]]:
    if os.name == "nt":
        # Only use TinyCC bundled with triton-windows; never import triton or touch GPU.
        compiler = Path(
            str(distribution("triton-windows").locate_file("triton/runtime/tcc/tcc.exe"))
        )
        if verify_pinned_tcc:
            expected = load_night01_freeze_lock()["compiler_sha256"]
            verify_file_sha256(compiler, expected)
        return compiler, ["-shared"]

    compiler = Path(str(distribution("ziglang").locate_file("ziglang/zig")))
    flags = [
        "cc",
        "-O2",
        "-ffp-contract=off",
        "-shared",
        "-fPIC",
        "-fdeclspec",
        "-Wno-ignored-attributes",
    ]
    return compiler, flags


def _format_defines(defines: Mapping[str, str | int | None] | None) -> list[str]:
    if not defines:
        return []
    flags: list[str] = []
    for key in sorted(defines):
        value = defines[key]
        if value is None:
            flags.append(f"-D{key}")
        else:
            flags.append(f"-D{key}={value}")
    return flags


def compile_file(
    src: Path,
    *,
    mujoco_headers: bool = False,
    include_dirs: Sequence[Path] = (),
    defines: Mapping[str, str | int | None] | None = None,
    cache_dir: Path | None = None,
    verify_pinned_tcc: bool = True,
) -> Path:
    """Compile a C translation unit into a fingerprinted shared library."""
    src = Path(src).resolve()
    compiler, base_flags = _resolve_compiler(verify_pinned_tcc=verify_pinned_tcc)
    mj_headers = Path(mj.__file__).parent / "include"

    inc_dirs: list[Path] = []
    if POLICIES_DIR.is_dir():
        inc_dirs.append(POLICIES_DIR)
    for d in include_dirs:
        p = Path(d).resolve()
        if p not in inc_dirs:
            inc_dirs.append(p)
    if (mujoco_headers or os.name != "nt") and mj_headers.is_dir() and mj_headers not in inc_dirs:
        inc_dirs.append(mj_headers)

    flags = list(base_flags)
    for d in inc_dirs:
        flags.extend(["-I" + str(d)] if os.name == "nt" else ["-I", str(d)])
    flags.extend(_format_defines(defines))

    fingerprint = hashlib.sha256(src.read_bytes())
    fingerprint.update(
        str((platform.machine(), sys.platform, mj.__version__, flags)).encode("utf-8")
    )
    fingerprint.update(str(compiler.stat().st_size).encode("utf-8"))
    if os.name == "nt":
        libtcc = compiler.parent / "libtcc.dll"
        if libtcc.is_file():
            fingerprint.update(libtcc.read_bytes())

    # Hash supervisor C headers so header edits invalidate compiled cache automatically.
    if SUPERVISOR_DIR.is_dir():
        for header in sorted(SUPERVISOR_DIR.glob("*.h")):
            fingerprint.update(header.relative_to(POLICIES_DIR).as_posix().encode("utf-8"))
            fingerprint.update(header.read_bytes())
    for d in include_dirs:
        p = Path(d).resolve()
        if p.is_dir() and p != POLICIES_DIR and p != mj_headers:
            for header in sorted(p.rglob("*.h")):
                fingerprint.update(header.relative_to(p).as_posix().encode("utf-8"))
                fingerprint.update(header.read_bytes())
    if mujoco_headers and (mj_headers / "mujoco").is_dir():
        for header in sorted((mj_headers / "mujoco").glob("*.h")):
            fingerprint.update(header.read_bytes())

    cache = cache_dir or DEFAULT_CACHE_DIR
    cache.mkdir(parents=True, exist_ok=True)
    suffix = {"win32": ".dll", "darwin": ".dylib"}.get(sys.platform, ".so")
    dest = cache / f"{src.stem}-{fingerprint.hexdigest()[:20]}{suffix}"
    if not dest.exists():
        with tempfile.TemporaryDirectory(dir=cache) as tmp:
            out = Path(tmp) / dest.name
            subprocess.run([str(compiler), *flags, "-o", str(out), str(src)], check=True)
            try:
                out.rename(dest)
            except FileExistsError:
                if not dest.is_file():
                    raise
    return dest


def compile_source(
    name: str,
    code: str | bytes,
    *,
    mujoco_headers: bool = False,
    include_dirs: Sequence[Path] = (),
    defines: Mapping[str, str | int | None] | None = None,
    cache_dir: Path | None = None,
    verify_pinned_tcc: bool = True,
) -> Path:
    """Write ``code`` to a temporary ``.c`` file and compile it with content caching."""
    cache = cache_dir or DEFAULT_CACHE_DIR
    cache.mkdir(parents=True, exist_ok=True)
    payload = code.encode("utf-8") if isinstance(code, str) else code
    with tempfile.TemporaryDirectory(dir=cache) as directory:
        src = Path(directory) / f"{name}.c"
        src.write_bytes(payload)
        return compile_file(
            src,
            mujoco_headers=mujoco_headers,
            include_dirs=include_dirs,
            defines=defines,
            cache_dir=cache,
            verify_pinned_tcc=verify_pinned_tcc,
        )


def load_library(path: Path) -> ct.CDLL:
    """Load a compiled shared library on 64-bit little-endian Python."""
    if sys.byteorder != "little" or ct.sizeof(ct.c_void_p) != 8:
        raise RuntimeError("Compiled C controllers require 64-bit little-endian Python")
    return ct.CDLL(str(path))


class CPolicy:
    """Safe typed Python wrapper around a compiled C controller shared library."""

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
    ) -> CPolicy:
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
