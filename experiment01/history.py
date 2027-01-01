"""Read-only, exploratory replay of existing low-rate HD1910 frame logs.

No device libraries or imports from the old project. Odometry isn't ground truth.
"""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
from hashlib import sha256
from pathlib import Path

import numpy as np

from lab.policy import PROFILES

from .score import angles
from .simulator import Sim


def explore(base):
    s = Sim()
    for p in sorted(base.rglob("frames.jsonl")):
        rows = [
            json.loads(r)
            for r in p.read_text(encoding="utf-8-sig").splitlines()
            if r.strip()
        ]
        rec = {
            "id": p.parent.name,
            "sha256": sha256(p.read_bytes()).hexdigest(),
            "n": len(rows),
        }
        if len(rows) < 2 or not all(
            "gyro" in r and "safety" in r and r.get("policy") == "walk" for r in rows
        ):
            yield rec | {"skip": "no walk samples"}
            continue
        t = np.array([r["tick"] for r in rows], dtype=np.int64)
        dt = (t - t[0]) * 1.0e-9
        rec.update(
            duration=dt[-1],
            median_ms=float(np.median(np.diff(dt)) * 1000),
            max_gap_ms=float(np.max(np.diff(dt)) * 1000),
            missing_joint_frames=sum("joints" not in r for r in rows),
            missing_target_frames=sum("targets" not in r for r in rows),
            missing_action_frames=sum("actions" not in r for r in rows),
        )
        if not np.all(np.diff(t) > 0):
            yield rec | {"skip": "nonmonotone"}
            continue
        mov = np.array([r["move"]["applied"] for r in rows])
        gyro = np.array([r["gyro"] for r in rows])
        g = np.array([r["safety"]["gravity"] for r in rows])
        head = np.array([r["head"] for r in rows])
        v = np.array([r["battery"]["volts"] for r in rows])
        if any(r["safety"]["fallen"] or r["safety"]["limp"] for r in rows):
            yield rec | {"skip": "safety flag"}
            continue
        times = np.arange(0.0, dt[-1] + 0.01, 0.02)
        steps = (np.searchsorted(dt, times, side="right") - 1).clip(min=0)
        x = np.zeros((len(times), 44))
        x[:, :3] = mov[steps]
        x[:, 3:7] = head[steps]
        grid = np.rint(dt / 0.02).astype(int)
        static = (
            (np.max(np.abs(mov), axis=1) < 1.0e-4)
            & (dt > 0.6)
            & (np.linalg.norm(gyro, axis=1) < 0.04)
        )
        walk = mov[:, 0] > 0.12
        rec.update(
            walking=int(walk.sum()),
            still=int(static.sum()),
            median_voltage=float(np.median(v)),
        )

        def compare(mask, name, rec=rec, g=g, gyro=gyro):
            if mask.any():
                rec[name] = {
                    "tilt": float(
                        np.median(
                            np.degrees(
                                np.arctan2(
                                    np.linalg.norm(g[mask, :2], axis=1), -g[mask, 2]
                                )
                            )
                        )
                    ),
                    "abs_gyro": np.median(abs(gyro[mask]), axis=0).tolist(),
                    "gyro": np.median(gyro[mask], axis=0).tolist(),
                }

        compare(static, "stationary")
        compare(walk, "moving")
        rec["profiles"] = {}
        for prof in PROFILES:
            c = s.reset(0, 0, prof)
            c.voltage = float(np.median(v))
            y = s.run("onnx", x)
            if len(y) <= grid[-1]:
                rec["profiles"][prof] = {"skip": "truncated"}
                continue
            tilt, _yaw = angles(y)
            rep = {}
            for mask, name in [(static, "stationary"), (walk, "moving")]:
                if not mask.any():
                    continue
                k = grid[mask]
                rep[name] = {
                    "tilt": float(np.median(tilt[k])),
                    "abs_gyro": np.median(abs(y[k, 16:19]), axis=0).tolist(),
                }
            rec["profiles"][prof] = rep
        yield rec


if __name__ == "__main__":
    source = Path("../microduck-agent/run/hd1910-check")
    out = Path("experiment01/evidence/historical.json")
    data = list(explore(source))
    out.write_text(json.dumps(data, indent=1) + "\n", encoding="utf8", newline="\n")
    print("logs", len(data), "eligible", sum("skip" not in r for r in data))
    for k in ["median_ms", "max_gap_ms", "median_voltage"]:
        z = [r[k] for r in data if k in r]
        print(k, np.percentile(z, [0, 50, 100]))
    for key, n in [("stationary", "still"), ("moving", "walking")]:
        items = [r for r in data if r.get(n, 0) >= 5]
        print(
            key,
            len(items),
            "gyro median",
            np.median([r[key]["gyro"] for r in items], 0),
        )
        for prof in PROFILES:
            err = [
                r["profiles"][prof][key]["tilt"] - r[key]["tilt"]
                for r in items
                if key in r["profiles"][prof]
            ]
            print(prof, len(err), np.round(np.percentile(np.abs(err), [50, 95]), 3))
