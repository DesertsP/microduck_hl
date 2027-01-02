"""Integrity checks and an isolated CPU build. No SDK, robot, TCC or trial cache."""
import ctypes as ct
import hashlib
import json
import os
import platform
import subprocess
import sys
import tempfile
from pathlib import Path

import mujoco as mj
import numpy as np
from importlib.metadata import distribution

from .frozen_env import Sim, callback

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
TRIAL = ROOT / "research" / "experiment01"
PKG = ROOT / "policies" / "night01_main"
ENGINE = TRIAL / "engine.c"
PHYSICS = "774801df45376fffb80aa61336deeda8b8ee1317e06813993774fc9ed082d3d8"


def checked(path, expected):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != expected:
        raise ValueError(f"SHA-256 mismatch: {path.name}")
    return raw


def verify():
    inputs = json.loads((TRIAL / "FROZEN.json").read_bytes())["inputs"]
    for name in ("assets.lock.json", "experiment01/engine.c", "experiment01/score.py", "experiment01/revision.py"):
        # The immutable manifest uses the directory name at freeze time.
        key = name.replace("experiment01/", "night01/", 1)
        target = TRIAL / name.removeprefix("experiment01/") if name.startswith("experiment01/") else ROOT / name
        checked(target, inputs[key])
    assets = json.loads((ROOT / "assets.lock.json").read_bytes())
    for name, sha in assets.items():
        if name.startswith("robot/"):
            checked(HERE / name, sha)
    physics = json.loads(checked(HERE / "physics.json", PHYSICS))
    manifest = json.loads(checked(PKG / "manifest.json", inputs["night01/release/night01_main/manifest.json"]))
    for name in ("controller.c", "constants.bin"):
        checked(PKG / name, manifest["sha256"][name])
    return physics, manifest, assets


def shared_library():
    folder = Path(mj.__file__).parent
    if sys.platform == "win32":
        return folder / "mujoco.dll"
    pattern = "libmujoco*.dylib" if sys.platform == "darwin" else "libmujoco.so*"
    files = {p.resolve() for p in folder.glob(pattern) if "filament" not in p.name}
    if len(files) != 1:
        raise RuntimeError(f"Expected a single MuJoCo shared library in {folder}")
    return files.pop()


def build(src, headers_needed=False):
    headers_needed = headers_needed or src == ENGINE
    folder = Path(mj.__file__).parent
    headers = folder / "include"
    if os.name == "nt":
        # Only the TinyCC toolchain is used. Never import triton or load a GPU.
        compiler = Path(distribution("triton-windows").locate_file("triton/runtime/tcc/tcc.exe"))
        expected = json.loads((TRIAL / "FROZEN.json").read_bytes())["compiler_sha256"]
        checked(compiler, expected)
        flags = ["-shared"]
        if headers_needed:
            flags += ["-I" + str(headers)]
    else:
        compiler = Path(distribution("ziglang").locate_file("ziglang/zig"))
        flags = ["cc", "-O2", "-ffp-contract=off", "-shared", "-fPIC", "-fdeclspec",
                 "-Wno-ignored-attributes", "-I", str(headers)]
    fingerprint = hashlib.sha256(src.read_bytes())
    fingerprint.update(str((platform.machine(), sys.platform, mj.__version__, flags)).encode())
    fingerprint.update(str(compiler.stat().st_size).encode())
    if os.name == "nt":
        fingerprint.update((compiler.parent / "libtcc.dll").read_bytes())
    if headers_needed:
        for header in sorted((headers / "mujoco").glob("*.h")):
            fingerprint.update(header.read_bytes())
    cache = HERE / ".build"
    cache.mkdir(exist_ok=True)
    suffix = {"win32": ".dll", "darwin": ".dylib"}.get(sys.platform, ".so")
    dest = cache / f"{src.stem}-{fingerprint.hexdigest()[:20]}{suffix}"
    if not dest.exists():
        with tempfile.TemporaryDirectory(dir=cache) as tmp:
            out = Path(tmp) / dest.name
            subprocess.run([str(compiler), *flags, "-o",
                            str(out), str(src)], check=True)
            try:
                out.rename(dest)
            except FileExistsError:
                if not dest.is_file():
                    raise
    return dest


def compile_text(name, code, headers_needed=False):
    # Compile only internally composed sources. build() fingerprints the text,
    # compiler and headers and keeps built libraries under the ignored cache.
    cache = HERE / ".build"
    cache.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=cache) as directory:
        src = Path(directory) / (name + ".c")
        src.write_bytes(code.encode("utf8"))
        return build(src, headers_needed)


class Runtime:
    def __init__(self, model=None):
        if sys.byteorder != "little" or ct.sizeof(ct.c_void_p) != 8:
            raise RuntimeError("Requires a 64-bit little-endian Python")
        physics, self.manifest, assets = verify()
        self.physics = physics
        self.actions = None
        self.sim = Sim(physics, build(ENGINE), shared_library())
        self.lib = ct.CDLL(str(build(PKG / "controller.c")))
        self.params = np.fromfile(PKG / "constants.bin", dtype="<f8")
        self.params.flags.writeable = False
        self.lib.duck_check.argtypes = (ct.c_void_p, ct.c_int)
        if (self.params.size != self.manifest["doubles"] or
                self.lib.duck_check(self.params.ctypes.data, self.params.size) != 1):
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
