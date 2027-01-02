"""Offline-only causal state splice for seven historical development failures."""

import ctypes as ct
import json
from pathlib import Path

import numpy as np

from . import direction, omni, unified
from .score import angles, sliding, support, switches
from .simulator import Controller, Onnx, Sim, callback

CASES = (
    (330002, "cw", 250),
    (330008, "cw", 250),
    (330010, "mixL", 250),
    (330042, "right", 250),
    (330022, "pivot", 250),
    (330033, "back", 72),
    (330033, "mixR", 72),
)


def baseline():
    return unified.combine(
        unified.starting(), direction.params(10, brake=0), unified.recovery()
    )


def record(sim, y, seg):
    r = omni.assess_motion(y, seg)
    t = angles(y)[0]
    onset = np.flatnonzero(t >= 10.0)
    end = int(onset[0]) if len(onset) else len(y)
    k = seg[-1][1]
    r.update(
        first10=None if not len(onset) else end,
        slip_before=float(sliding(y[: max(1, end)])),
        steps_before=switches(support(y[50 : max(51, end)])),
        end_tilt=float(t[-1]),
        support_at_stop=int(support(y)[k - 1]) if k <= len(y) else None,
        imu_ms=int(sim.c.imu_lag * 20),
        act_ms=int(sim.c.lag * 5),
        floor=list(sim.c.ground)[:2],
    )
    return r


def splice(sim, x, fn, p, net, t):
    tick = 0
    code = ct.cast(fn, Controller)

    @Controller
    def act(params, state, obs, out):
        nonlocal tick
        tick += 1
        return (net if tick > t else code)(params, state, obs, out)

    return sim.run(act, x, p)


def main(directory):
    path = Path("runs") / directory
    path.mkdir(exist_ok=False)
    s = Sim()
    model = Onnx()
    net = callback(model)
    versions = {
        "old": (omni.build(), omni.parameters(1, 1)),
        "current": (unified.build(), baseline()),
        "onnx": ("onnx", None),
        "runtime": ("onnx", None),
    }
    items = []
    for i, name, t in CASES:
        x, seg = omni.generate(i, name)
        for label, (fn, p) in versions.items():
            s.reset(i, i % 4, profile="execution" if label == "runtime" else "export")
            y = s.run(fn, x, p)
            base = {"seed": i, "task": name, "policy": label}
            result = record(s, y, seg)
            items.append({**base, "setting": "default", **result})
            if label not in ("old", "current"):
                continue
            query = []
            for j in range(max(0, t - 15), min(len(y), t + 65)):
                o = np.zeros(61, dtype="f")
                o[:34] = y[j, 16:50]
                if j:
                    o[34:48] = y[j - 1, 50:64]
                o[48:51] = x[j, :3]
                query.append(np.r_[j, o[:51], y[j, 50:64], model(o)])
            np.save(path / f"{i}-{name}-{label}.npy", np.array(query))
            for setting in ("imu0", "execution20", "swap", "average", "early", "late"):
                s.reset(i, i % 4)
                if setting == "imu0":
                    s.c.imu_lag = 0
                if setting == "execution20":
                    s.c.lag = 4
                if setting in ("swap", "average"):
                    a = np.array(s.c.ground).reshape(3, 2)
                    s.c.ground[:] = (
                        a[:, ::-1] if setting == "swap" else np.repeat(a.mean(1), 2)
                    ).ravel()
                if setting in ("early", "late"):
                    if setting == "late" and result["first10"] is None:
                        continue
                    at = t if setting == "early" else result["first10"] + 1
                    z = splice(s, x, fn, p, net, at)
                    if not np.array_equal(y[:at], z[:at]):
                        raise ValueError("prefix changed")
                else:
                    z = s.run(fn, x, p)
                items.append(
                    {
                        **base,
                        "setting": setting,
                        "at": at if setting in ("early", "late") else None,
                        **record(s, z, seg),
                    }
                )
    (path / "stats.jsonl").write_text("".join(json.dumps(r) + "\n" for r in items))
    for r in items:
        if r["setting"] == "default" and r["policy"] in ("old", "current"):
            print(
                r["seed"],
                r["task"],
                r["policy"],
                r["ticks"],
                r["hard"],
                r["errors"],
                r["stop"],
            )


if __name__ == "__main__":
    import sys

    main(sys.argv[1])
