"""Assemble the plain-C independent controller. No dynamic code at deployment."""

import hashlib
import os
from pathlib import Path

from .build import CACHE, compile_c

HERE = Path(__file__).resolve().parent


def source():
    def take(file):
        return (HERE / file).read_text(encoding="utf8")

    parts = [
        take("linear.h"),
        take("quiet.h"),
        take("hold.h").replace('#include "quiet.h"', ""),
    ]
    nav = take("nav.c").split('#include "quiet.h"')[1]
    parts.append(nav.split("API int control")[0])
    parts.append(take("brake.c").split("#undef control")[1].split("API int control")[0])
    parts.append(take("program.c"))
    return "\n".join(parts)


def compile_program():
    content = source().encode()
    CACHE.mkdir(exist_ok=True, parents=True)
    path = CACHE / ("program-" + hashlib.sha256(content).hexdigest()[:12] + ".c")
    if not path.exists():
        tmp = path.with_suffix(f".{os.getpid()}.tmp")
        tmp.write_bytes(content)
        try:
            tmp.rename(path)
        except FileExistsError:
            tmp.unlink()
    return compile_c(path)
