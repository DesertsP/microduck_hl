"""Run with python -I -S. Inputs: trusted release, compiled library, test vectors.
Only the Python standard library and the C controller are needed here."""

import ctypes as ct
import hashlib, json, sys, time, math
from pathlib import Path

P = ct.c_void_p
I = ct.c_int
D = ct.c_double


def timing(a):
    a = sorted(a)
    return dict(
        n=len(a),
        p50_us=a[len(a) // 2] / 1e3,
        p99_us=a[math.ceil(0.99 * len(a)) - 1] / 1e3,
        worst_us=max(a) / 1e3,
        over20ms=sum(v > 20000000 for v in a),
    )


def check(folder, dll, vectors):
    if not sys.flags.isolated or not sys.flags.no_site or not __debug__:
        raise RuntimeError("Use -I -S")

    def offline(evt, args):
        if evt.startswith(("socket.", "subprocess.")):
            raise RuntimeError("offline")

    sys.addaudithook(offline)
    root = Path(folder)
    meta = json.loads((root / "manifest.json").read_bytes())
    for k, v in meta["sha256"].items():
        assert hashlib.sha256((root / k).read_bytes()).hexdigest() == v
    buf = bytearray((root / "constants.bin").read_bytes())
    n = meta["doubles"]
    assert sys.byteorder == "little" and len(buf) == 8 * n
    p = (D * n).from_buffer(buf)
    l = ct.CDLL(str(Path(dll).resolve()))
    l.duck_check.argtypes = [P, I]
    l.duck_profile.argtypes = [I, P]
    l.duck_step.argtypes = [P, P, P, P, I]
    l.duck_action.argtypes = [P, P, P, P, I, I]
    l.duck_reset.argtypes = [P]
    l.duck_reset.restype = None
    assert l.duck_check(p, n) == 1 and l.duck_check(p, n - 1) == 0
    state = (D * 4096)()
    obs = (D * 61)()
    raw = (D * 14)()
    profile = (D * 3)()
    vectors = Path(vectors)
    plan = json.loads((vectors / "cases.json").read_bytes())
    wall = []
    cpu = []
    cycles = []

    # Wall time includes preemption and ctypes overhead. Windows thread_time
    # often advances in 15.625 ms ticks, so log scheduled thread cycles too.
    def counter():
        return 0

    if sys.platform == "win32":
        api = ct.WinDLL("kernel32", use_last_error=True)
        api.GetCurrentThread.restype = P
        api.QueryThreadCycleTime.argtypes = (P, ct.POINTER(ct.c_ulonglong))
        handle = api.GetCurrentThread()
        count = ct.c_ulonglong()

        def counter():
            if not api.QueryThreadCycleTime(handle, ct.byref(count)):
                raise ct.WinError(ct.get_last_error())
            return count.value

    groups = {}
    delta = 0.0
    for case in plan:
        f = vectors / case["file"]
        rows = (D * (f.stat().st_size // 8)).from_buffer_copy(f.read_bytes())
        width = 61 + 14 + 4
        assert len(rows) == width * case["n"]
        slot = case["slot"]
        assert l.duck_profile(slot, profile) == 0
        assert list(profile) == case["profile"]
        high = 0.0
        for repeat in range(2):
            l.duck_reset(state)
            assert all(v == 0.0 for v in state)
            d = hashlib.sha256()
            for t in range(case["n"]):
                offset = t * width
                ct.memmove(obs, ct.byref(rows, offset * 8), 61 * 8)
                flags, status, phase, reason = map(int, rows[offset + 75 : offset + 79])
                start = time.perf_counter_ns()
                c = time.thread_time_ns()
                mark = counter()
                r = (
                    l.duck_step(p, state, obs, raw, flags)
                    if not slot
                    else l.duck_action(p, state, obs, raw, flags, slot)
                )
                cycles.append(counter() - mark)
                cpu.append(time.thread_time_ns() - c)
                wall.append(time.perf_counter_ns() - start)
                assert r == status and state[0] == phase and state[9] == reason, (
                    case,
                    t,
                    r,
                    status,
                    state[0],
                    phase,
                    state[9],
                    reason,
                )
                d.update(bytes([r, phase, reason]))
                if not r:
                    d.update(bytes(raw))
                    for j in range(14):
                        x = abs(raw[j] - rows[offset + 61 + j]) * profile[0]
                        assert math.isfinite(x) and x <= 1e-5, (case, t, j, x)
                        high = max(high, x)
            if not repeat:
                initial = d.hexdigest()
            else:
                assert d.hexdigest() == initial
        delta = max(delta, high)
        groups[case["name"]] = [case["n"], high, initial]
    # Standalone invalid observation, telemetry and mode interlocks.
    for bad in [float("inf"), float("-inf"), float("nan"), 1.0e6]:
        l.duck_reset(state)
        obs = (D * 61)()
        obs[5] = -1.0
        obs[1] = bad
        assert l.duck_step(p, state, obs, raw, 31) == 2
        obs[1] = 0.0
        assert l.duck_step(p, state, obs, raw, 31) == 2
    for bit in (1, 2, 4, 8, 16):
        l.duck_reset(state)
        assert l.duck_step(p, state, obs, raw, 31 - bit) == 2
    l.duck_reset(state)
    assert l.duck_action(p, state, obs, raw, 31, 1) == 2
    l.duck_reset(state)
    assert l.duck_step(p, state, obs, raw, 31) == 0
    assert l.duck_action(p, state, obs, raw, 223, 1) == 2
    l.duck_reset(state)
    assert l.duck_action(p, state, obs, raw, 223, 5) == 0
    assert l.duck_step(p, state, obs, raw, 31) == 2
    assert hashlib.sha256(buf).hexdigest() == meta["sha256"]["constants.bin"]
    assert not set(sys.modules).intersection(
        {"numpy", "torch", "onnx", "onnxruntime", "mujoco"}
    )
    print(
        json.dumps(
            dict(
                key=meta["id"],
                cases=groups,
                bytes=len(buf),
                state=ct.sizeof(state),
                dll=Path(dll).stat().st_size,
                max_rad=delta,
                wall=timing(wall),
                thread=timing(cpu),
                cycles_p99=sorted(cycles)[math.ceil(len(cycles) * 0.99) - 1],
                cycles_max=max(cycles),
                wall_outliers=[
                    [v, cycles[i]] for i, v in enumerate(wall) if v > 20000000
                ],
                isolated=True,
            )
        )
    )


if __name__ == "__main__":
    check(*sys.argv[1:])
