"""Acquisition window between quiet equilibrium and first stride."""

import ctypes as ct
import hashlib
import os

from .build import CACHE, compile_c
from .simulator import HERE
from .steady import source as steady_source


def source():
    text = steady_source()
    if text.count("API int control(") != 1:
        raise ValueError("unexpected source")
    return (
        text.replace("API int control(", "static int stepper(")
        + "\n"
        + (HERE / "prime.c").read_text()
    )


def build():
    content = source().encode()
    path = CACHE / ("prime-" + hashlib.sha256(content).hexdigest()[:12] + ".c")
    if not path.exists():
        tmp = path.with_suffix(f".{os.getpid()}.tmp")
        tmp.write_bytes(content)
        try:
            tmp.rename(path)
        except FileExistsError:
            tmp.unlink()
    return ct.CDLL(str(compile_c(path))).control
