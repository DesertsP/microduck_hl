"""Local C compiler for the offline simulator and independent controllers."""

import hashlib
import os
import shutil
import subprocess
import sys
import sysconfig
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / "runs" / "build"


def compiler():
    specified = os.environ.get("DUCK_CC") or shutil.which("tcc")
    if specified:
        return Path(specified)
    candidates = list(
        (Path(os.environ["LOCALAPPDATA"]) / "uv/cache/archive-v0").glob(
            "*/triton/runtime/tcc/tcc.exe"
        )
    )
    if not candidates:
        raise FileNotFoundError("Set DUCK_CC to tcc.exe")
    return candidates[0]


def compile_c(src, sim=False, extra=()):
    src = Path(src).resolve()
    cc = compiler()
    inc = Path(sysconfig.get_path("purelib")) / "mujoco/include"
    key = hashlib.sha256(
        cc.read_bytes()
        + src.read_bytes()
        + b"".join(Path(p).read_bytes() for p in extra)
    )
    if sim:
        key.update((inc / "mujoco/mjdata.h").read_bytes())
    CACHE.mkdir(exist_ok=True, parents=True)
    lib = CACHE / (src.stem + "-" + key.hexdigest()[:12] + ".dll")
    if not lib.exists():
        tmp = lib.with_suffix("." + str(os.getpid()) + ".dll")
        subprocess.run(
            [
                str(cc),
                *(["-I" + str(inc)] if sim else []),
                "-shared",
                "-o",
                str(tmp),
                str(src),
            ],
            check=True,
        )
        try:
            tmp.rename(lib)
        except FileExistsError:
            tmp.unlink()
    return lib


if __name__ == "__main__":
    print(compile_c(sys.argv[1], True))
