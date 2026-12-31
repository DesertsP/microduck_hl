"""Independent motor interventions. Index order follows the deployment contract."""

import numpy as np

from . import payload


def cases():
    out = {"nominal": {}}
    for label, a in (("L", 0), ("R", 9)):
        leg = list(range(a, a + 5))
        for group, axes in [("Leg", leg), ("Knee", [a + 3]), ("Ankle", [a + 4])]:
            out[label + group + "Weak"] = {
                "torque": [axes, 0.8 if group == "Knee" else 0.9]
            }
            for lag in [1, 2, 4]:
                out[f"{label}{group}Lag{lag * 5}"] = {"lag": [axes, lag]}
            if group != "Ankle":
                for k in (5, 10, 20):
                    out[f"{label}{group}Warm{k}"] = {"heat": [axes, k]}
        out[label + "AnkleSlow"] = {"speed": [[a + 4], 0.8]}
        out[label + "LegGain"] = {"gain": [leg, 0.9]}
        out[label + "LegFriction"] = {"friction": [leg, 1.2]}
        out[label + "LegGap"] = {"gap": [leg, 1.3]}
        out[label + "AnkleDrop"] = {"drop": a + 4}
        out[label + "LegHot20"] = {"heat": [leg, 20], "hot": True}
        for name, j in [("Hip", a + 2), ("Knee", a + 3)]:
            for angle in [-1, 1, -3, 3]:
                out[f"{label}{name}Zero{angle:+}"] = {
                    "zero": [[j], [angle if a == 0 else -angle]]
                }
        out[label + "WornLowHot"] = {
            "torque": [leg, 0.9],
            "friction": [leg, 1.2],
            "gap": [leg, 1.3],
            "heat": [leg, 20],
            "hot": True,
            "power": "lowSag",
        }
        out[label + "LoadWeak"] = {
            "torque": [leg, 0.9],
            "payload": {"left": 10 if a == 0 else -10, "legsy": 3 if a == 0 else -3},
        }
        out[label + "LoadOnly"] = {
            "payload": {"left": 10 if a == 0 else -10, "legsy": 3 if a == 0 else -3}
        }
    for angle in [-1, 1, -3, 3]:
        for idx, label in [("zero", "Mount"), ("bias", "Read")]:
            out[f"ankle{label}{angle:+}"] = {idx: [[4, 13], [angle, -angle]]}
        out[f"ankleParallel{angle:+}"] = {"zero": [[4, 13], [angle, angle]]}
    for power in [
        "high",
        "low",
        "ramp",
        "sag",
        "lowSag",
        "lowFloor",
        "rampFloor",
        "lowSagFloor",
        "severe",
        "lowClamp",
        "rampClamp",
        "highLoad",
    ]:
        out[power] = {"power": power}
    for k in (5, 10, 20):
        out[f"warm{k}"] = {"heat": [list(range(14)), k]}
        out[f"timed{k}"] = {"heat": [list(range(14)), k], "timed": True}
    out["hot20"] = {"heat": [list(range(14)), 20], "hot": True}
    for field in ["torque", "speed", "gain", "lag", "gap", "friction", "mix"]:
        out["joint_" + field] = {"field": field}
    out["jitter"] = {"jitter": True}
    out["mixedFault"] = {
        "jitter": True,
        "field": "mix",
        "power": "rampFloor",
        "heat": [list(range(14)), 10],
        "drop": 4,
    }
    return out


POWER = {
    "highLoad": (7.86, 0.12, 7.0, 0.0),
    "lowClamp": (7.04, 0.12, 7.0, 0.0),
    "rampClamp": (7.86, 0.12, 7.0, 90.0),
    "high": (7.86, 0.0, 7.0, 0.0),
    "low": (7.04, 0.0, 7.0, 0.0),
    "ramp": (7.86, 0.0, 7.0, 90.0),
    "sag": (7.86, 0.48, 7.0, 0.0),
    "lowSag": (7.04, 0.48, 7.0, 0.0),
    "lowFloor": (7.04, 0.12, 6.4, 0.0),
    "rampFloor": (7.86, 0.12, 6.4, 90.0),
    "lowSagFloor": (7.04, 0.48, 6.4, 0.0),
    "severe": (7.04, 0.48, 6.8, 0.0),
}


def configure(s, seed, p, n):
    if "payload" in p:
        payload.reset(s, seed, p["payload"])
    else:
        s.reset(seed, seed % 4)
    c = s.c
    ax = np.zeros((6, 14))
    ax[:3] = 1.0
    model = np.array([0.0, 7.04, 7.0, 0.0, 0.0, 0.0, 0.0, 0.135])
    faults = np.zeros((n, 14))
    health = np.zeros((n, 32))
    for j, label in enumerate(["torque", "speed", "gain", "lag"]):
        if label in p:
            idx, value = p[label]
            ax[j, idx] = value
    if "friction" in p:
        idx, value = p["friction"]
        for i in idx:
            c.fr[i] *= value
    if "gap" in p:
        idx, value = p["gap"]
        s.m.jnt_range[2::2][idx] *= value
    if "zero" in p:
        idx, value = p["zero"]
        ax[5, idx] = np.deg2rad(value)
    if "bias" in p:
        idx, value = p["bias"]
        for j, v in zip(idx, value, strict=True):
            c.bias[j] -= np.deg2rad(v)
    if "power" in p:
        c.voltage, c.drop, model[2], model[0] = POWER[p["power"]]
    if "heat" in p:
        idx, value = p["heat"]
        ax[4, idx] = 0.01 * value
        model[4] = 40.0
        model[6] = float(p.get("hot", False))
        if p.get("timed"):
            model[4] = 1e20
            model[5] = 60.0
    if "jitter" in p:
        r = np.random.default_rng([seed, 9881])
        faults[:] = r.choice([0, 1, 2], size=(n, 1), p=[0.90, 0.08, 0.02])
    if "drop" in p:
        r = np.random.default_rng([seed, 9882])
        faults[r.uniform(size=n) < 0.03, p["drop"]] = -1
    field = p.get("field")
    if field:
        for j, k in enumerate(["torque", "speed", "gain", "lag", "friction", "gap"]):
            if field not in (k, "mix"):
                continue
            r = np.random.default_rng([seed, 9883 + j])
            if j < 3:
                ax[j] = r.uniform(0.9, 1.1, 14)
            elif j == 3:
                ax[3] = r.integers(-1, 3, 14)
            elif j == 4:
                c.fr[:] = np.array(c.fr) * r.uniform(0.8, 1.2, 14)
            else:
                s.m.jnt_range[2::2] *= r.uniform(0.7, 1.3, (14, 1))
    if "gap" in p or field in ["gap", "mix"]:
        s.w.reset(payload.Case())
        s.d = s.w.d
    s.bind(ax, model, faults, health)
    return health


def summarize(y, h):
    from .score import angles, sliding

    tilt, yaw = angles(y)
    n = len(y)
    h = h[:n]
    stats = {
        "lo_v": float(h[:, 2].min()),
        "min_pre_v": float(h[:, 1].min()),
        "clamp_fraction": float(h[:, 3].sum() / (4 * n)),
        "peak_loss": h[:, 4:18].max(0).round(5).tolist(),
        "rms": np.sqrt(h[:, 18:].mean(0)).round(5).tolist(),
    }
    for key, i, j in [("first", 0, min(1000, n)), ("last", max(0, n - 1000), n)]:
        stats[key] = [
            float(v)
            for v in [
                i,
                j,
                h[i:j, 2].mean(),
                h[i:j, 4:18].max(1).mean(),
                tilt[i:j].max(),
                sliding(y[i:j]),
                y[j - 1, 1] - y[i, 1],
                np.rad2deg(yaw[j - 1] - yaw[i]),
                y[j - 1, 0] - y[i, 0],
            ]
        ]
    return stats
