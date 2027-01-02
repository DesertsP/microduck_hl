"""Read-only indices of the pre-existing side-thread stationary experiment."""

import hashlib
import json
from collections import Counter
from pathlib import Path

import numpy as np


def overview(root=Path("../microduck_first_trial")):
    files = [
        "README.md",
        "stance-235724.json",
        "observe-235631.jsonl",
        "prestand-235924.json",
        "runtime69/duck-control/src/native_walk.c",
    ]
    sha = {p: hashlib.sha256((root / p).read_bytes()).hexdigest() for p in files}
    data = [
        json.loads(l) for l in (root / files[2]).read_text(encoding="utf8").splitlines()
    ]
    ix = [i for i, r in enumerate(data) if r[1] == "walk"]
    rows = [data[j] for j in ix]
    assert np.all(np.diff(ix) == 1)
    t = np.array([r[0] for r in rows] + [data[ix[-1] + 1][0]])
    g = np.array([r[2]["gravity"] for r in rows])
    tilt = np.degrees(
        np.arccos(np.clip(-g[:, 2] / np.linalg.norm(g, axis=1), -1.0, 1.0))
    )
    q = np.array([r[5] for r in rows])
    # These are joint positions, not synchronized targets or motor velocities.
    return {
        "source": "user-authorized separate field session, stationary segment only",
        "sha256": sha,
        "rows": len(data),
        "modes": Counter(r[1] for r in data),
        "initial_time_ns": int(t[0]),
        "end_time_ns": int(t[-1]),
        "duration_s": (int(t[-1]) - int(t[0])) * 1e-9,
        "frames": len(rows),
        "dt_ms": np.percentile(np.diff(t) * 1e-6, [0, 50, 95, 99, 100]).tolist(),
        "tilt_deg": [
            float(tilt[0]),
            float(tilt[-1]),
            float(tilt[-50:].mean()),
            float(tilt.max()),
        ],
        "gyro_peak_deg_s": float(
            np.linalg.norm(np.array([r[3] for r in rows]), axis=1).max() * 180 / np.pi
        ),
        "fallen": sum(bool(r[2]["fallen"]) for r in rows),
        "commands_nonzero": sum(any(r[4]["applied"]) for r in rows),
        "joint_position_channels": q.shape[1],
        "later_request": json.loads((root / files[3]).read_bytes())["move"][
            "requested"
        ],
    }


if __name__ == "__main__":
    r = overview()
    Path("experiment01/evidence/field.json").write_text(
        json.dumps(r, indent=1) + "\n", newline="\n"
    )
    print({k: v for k, v in r.items() if k != "sha256"})
