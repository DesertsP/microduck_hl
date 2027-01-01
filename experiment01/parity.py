"""Cross-check evaluation with an independent isolated fresh-process build."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import ctypes as ct
import json, sys, subprocess, shutil
from pathlib import Path
import numpy as np
from . import frozen, joystick, omni, simulator, skill_models
from .arena import Arena
from .build import compiler
from .rise_world import Rise


def collect(out, path, first):
    lib = frozen.test_library(path)
    p = np.fromfile(path / "constants.bin", dtype="<f8")
    lib.duck_step.argtypes = [ct.c_void_p] * 4 + [ct.c_int]
    lib.duck_action.argtypes = [ct.c_void_p] * 4 + [ct.c_int] * 2
    cases = []

    def test(s, x, key, flags=31, slot=0):
        rows = np.zeros((len(x), 79))
        t = 0
        if slot == 9:
            from . import seated_start
            parent,params = seated_start.prefix()

        @simulator.Controller
        def step(ptr, state, o, u):
            nonlocal t
            flag = int(flags if isinstance(flags, int) else flags[t])
            obs = np.ctypeslib.as_array(o, shape=(61,))
            a = np.ctypeslib.as_array(u, shape=(14,))
            buf = ct.cast(state, ct.POINTER(ct.c_double))
            rows[t, :61] = obs
            if slot == 9 and t < 150:
                r = parent(params.ctypes.data,state,o,u)
            elif slot:
                if slot == 9 and t == 150:
                    ct.memset(state,0,4096*8)
                r = lib.duck_action(ptr, state, o, u, flag, slot)
            else:
                r = lib.duck_step(ptr, state, o, u, flag)
            if r:
                a[:] = obs[34:48]
            rows[t, 61:75] = a
            rows[t, 75:] = flag, r, buf[0], buf[9]
            t += 1
            return 0

        y = s.run(step, x, p, stopx=10 if key == "long" else 0)
        assert len(y) == t and t > 0
        np.testing.assert_array_equal(
            y[:, 50:64], rows[:t, 61:75].astype("f").astype("d")
        )
        np.testing.assert_array_equal(rows[1:t, 34:48], y[:-1, 50:64])
        rows[:t, 61:75] = y[:, 50:64]
        filename = key + ".bin"
        start = 150 if slot == 9 else 0
        assert t > start
        rows[start:t].tofile(out / filename)
        cases.append(
            {
                "file": filename,
                "slot": slot,
                "name": key,
                "n": t - start,
                "profile": [s.c.scale, s.c.head, s.c.legs],
            }
        )

    s = simulator.Sim()
    for k, name in enumerate(
        ["short", "long", "blend", "pivot", "reverse", "axes", "broad"]
    ):
        i = first + k
        s.reset(i, i % 4)
        if name in ("short", "long"):
            x = simulator.inputs(i, name, 0.16)[0]
        elif name in ("blend", "pivot", "reverse"):
            x = omni.generate(i, name)[0]
        else:
            x = joystick.trace(i, name)[0]
        test(s, x, name)
    s = Rise()
    for k, name in enumerate(["front", "back", "left", "right", "block", "stale"]):
        u = np.full(500, 127.0)
        if name == "block":
            u.fill(63.0)
        if name == "stale":
            u[59] = 126.0
        x, _ = s.pose(
            first + k, "back" if k >= 4 else name, 500, "nominal", settled=True
        )
        test(s, x, name, u)
    a = Arena()
    for k, name in enumerate(frozen.SLOTS):
        x, h = a.prepare(first + k, name)
        test(a, x, name, 223, k + 1)
    x, h = a.prepare(first, "sitstand")
    test(a,x,"from_seated",223,9)
    (out / "cases.json").write_text(json.dumps(cases, indent=1))
    return cases


def run(key, path, first):
    out = Path("runs") / key
    out.mkdir(exist_ok=False)
    cases = collect(out, path, first)
    root = out / "standalone"
    shutil.copytree(path, root)
    dll = root / "native.dll"
    subprocess.run(
        [str(compiler()), "-shared", "-o", str(dll), str(root / "controller.c")],
        check=True,
    )
    script = root / "isolated.py"
    shutil.copyfile(frozen.HERE / "isolated.py", script)
    result = subprocess.check_output(
        [sys.executable, "-I", "-S", script.name, ".", dll.name, ".."], cwd=root
    )
    r = json.loads(result)
    r.update(
        first=first,
        inputs={c["file"]: frozen.digest(out / c["file"]) for c in cases},
        compiler=frozen.digest(compiler()),
        manifest=frozen.digest(path / "manifest.json"),
    )
    (out / "summary.json").write_text(json.dumps(r, indent=1))
    print(len(cases), r["max_rad"], r["thread"], r["wall"])


if __name__ == "__main__":
    run(sys.argv[1], Path(sys.argv[2]), int(sys.argv[3]))
