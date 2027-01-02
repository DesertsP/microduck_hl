"""Offline ABI smoke test. Run under WSL, without robot access."""
import ctypes as c
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

import portable

ROOT = Path(__file__).resolve().parents[1]
CROSS = Path.home() / ".cache/microduck-first-trial-69/bin/crosscc"
G37 = "1c11ed161b8a790d2e77e1bce9de517d98cab14ec8edbf49652fafca37a0d087"
Ptr = c.POINTER(c.c_double)


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def probe(lib, name, params, gains):
    lib.duck_check.argtypes = [Ptr, c.c_int]
    require(lib.duck_check(params, len(params)) == 1, name + " constants")
    if name == "sit":
        lib.brake_transfer.argtypes = [Ptr, Ptr]
        require(lib.brake_transfer((c.c_double * 4096)(), (c.c_double * 4096)()) == 0,
                "uninitialized transfer accepted")
        step = lib.duck_action
        args = (0, 1)
    else:
        lib.tune.argtypes = [Ptr]
        lib.tune.restype = None
        lib.tune(gains)
        step = lib.task_r
        args = (31, 1 | 4 | 256 | 512, 1, 1)  # synthetic takeover
    step.argtypes = [Ptr] * 4 + [c.c_int] * len(args)
    state = (c.c_double * 4096)()
    obs = (c.c_double * 61)()
    obs[5] = -1
    out = (c.c_double * 14)(*([99] * 14))
    require(step(params, state, obs, out, *args) == 2, name + " fault")
    require(list(out) == [99] * 14, name + " output changed on fault")


def main():
    lock = (ROOT / "v2/g37/original/lock.json").read_bytes()
    require(hashlib.sha256(lock).hexdigest() == G37, "unexpected G37 lock")
    spec = json.loads(lock)
    values = spec["sources"]["merged"][1]
    require(len(values) == 12, "G37 gains")
    gains = (c.c_double * 12)(*values)
    raw = bytearray((ROOT / "policies/night01_main/constants.bin").read_bytes())
    require(hashlib.sha256(raw).hexdigest() == spec["baseline"]["constants.bin"], "constants")
    params = (c.c_double * (len(raw) // 8)).from_buffer(raw)
    with tempfile.TemporaryDirectory() as tmp:
        portable.check(Path(tmp))
        for name in ("walk", "sit"):
            for arch, cc in (("host", "gcc"), ("arm64", str(CROSS))):
                target = Path(tmp) / f"{name}-{arch}.so"
                subprocess.run([cc, "-O2", "-ffp-contract=off", "-fPIC", "-shared",
                                "-Wl,-z,defs", name + ".c", "-lm", "-o", target],
                               cwd=tmp, check=True)
                if arch == "host":
                    probe(c.CDLL(str(target), mode=c.RTLD_LOCAL), name, params, gains)
                else:
                    require(target.read_bytes()[:6] == b"\x7fELF\x02\x01" and
                            target.read_bytes()[18:20] == b"\xb7\x00", "expected AArch64")
                    syms = subprocess.check_output(["nm", "-D", "--defined-only", target], text=True)
                    required = ("task_r", "tune", "candidate") if name == "walk" else ("duck_action", "brake_transfer")
                    require(set(required) <= set(syms.split()), name + " exports")
                print(name, arch, "OK", flush=True)


if __name__ == "__main__":
    main()
