"""Development oracle for native controller arithmetic."""

import ctypes as ct
from pathlib import Path

import numpy as np

from .hybrid import Rig
from .options import poly
from .simulator import inputs


def test(k="0-0.01", seed=125008):
    rig = Rig("nav.c")
    p = poly(k)
    x, _ = inputs(seed, "long", 0.16)
    y = rig.trial(p, seed, x[:480])
    a = np.load(Path("runs/nav01") / f"coef{k}.npz")
    z = np.column_stack(
        [
            y[:, 16:50],
            np.vstack((np.zeros(14), y[:-1, 50:64])),
            x[: len(y), 0].astype("f"),
        ]
    )
    z[:, 5] += 1
    d = z - np.roll(z, 1, axis=0)
    n = len(a["scale"])
    obs = np.column_stack((z, d[:, :3], d[:, 20:34], d[:, 34:48]))[:, :n] * a["scale"]
    row, col = np.triu_indices(n)
    q = np.column_stack((obs, obs[:, row] * obs[:, col])) @ a["coef"] + a["bias"]
    z[:, 5] -= 1
    replay = np.zeros(4096)
    u = np.zeros(14)
    ref = np.zeros(9)
    e = []
    action = []
    for i, frame in enumerate(z):
        arr = np.r_[frame, np.zeros(12)]
        rig.ctrl(*[ct.c_void_p(v.ctypes.data) for v in [p, replay, arr, u]])
        rate = -(frame[1] * frame[4] + frame[2] * frame[5]) / np.clip(
            frame[4] ** 2 + frame[5] ** 2, 0.6, 1.4
        )
        ref[1] += 0.13 * (rate - ref[1])
        walk = i >= 50
        ref[2] = ref[2] + 1 if walk else 0
        ref[3] = 0 if walk else ref[3] + 1
        ref[4] += 1
        if walk:
            ref[5] = 1
            fade = np.clip((ref[2] - 30) / 50, 0, 1)
            ref[6] += p[16] * (fade * q[i, 2] - ref[6])
            ref[7] += p[17] * (fade * q[i, 1] - ref[7])
            ref[0] += 0.02 * (rate + p[12] * np.clip(ref[6], -0.08, 0.08))
            ref[8] = np.clip(
                ref[8]
                + 0.02
                * (frame[48] * 0.74 * np.clip(ref[0], -0.35, 0.35) + p[13] * ref[7]),
                -0.6,
                0.6,
            )
            t = frame.copy()
            t[5] += 1
            corr = (
                p[3] - p[4] * ref[0] - p[5] * ref[1] - p[14] * ref[8] - p[15] * ref[7]
            )
            t = np.r_[
                t[:48], frame[48] * p[6] + p[7], p[8], np.clip(corr, -p[9], p[9]), 1.0
            ]
            m = int(p[0])
            idx = np.argmin(
                np.sum(
                    (p[148 : 148 + 52 * m].reshape(m, 52) - t * p[96:148]) ** 2, axis=1
                )
            )
            b = 148 + 52 * m + idx * 728
            raw = t @ p[b : b + 728].reshape(52, 14)
            limited = np.clip(
                raw,
                [
                    -0.43,
                    -0.295,
                    -0.85,
                    -0.85,
                    -0.85,
                    -0.85,
                    -0.85,
                    -0.85,
                    -0.34,
                    -0.51,
                    -0.47,
                    -0.85,
                    -0.85,
                    -0.76,
                ],
                [
                    0.51,
                    0.47,
                    0.85,
                    0.85,
                    0.76,
                    0.69,
                    0.85,
                    0.85,
                    0.34,
                    0.43,
                    0.295,
                    0.85,
                    0.85,
                    0.85,
                ],
            )
            action.append(abs(limited - u).max())
        else:
            ref[0] += 0.02 * rate
        e.append(np.abs(replay[:9] - ref))
    e = np.array(e)
    print(
        k,
        "error",
        e.max(),
        "requested",
        max(action),
        "mismatch from",
        np.where(np.max(e, axis=1) > 1e-9)[0][:3],
    )
    assert e.max() < 1e-9 and max(action) < 1e-9
    return e


if __name__ == "__main__":
    for k in ["0-0.01", "1-0.001", "2-0.001"]:
        test(k)
