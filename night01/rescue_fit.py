"""Fit local correction regulators for already-stopping observations.
The only labels are black-box actions on matching physical histories.
No teacher, hidden state, runtime clocks or intervention metadata in features.
"""

import json
import sys
import time
from pathlib import Path

import numpy as np

from . import fit, fit2, omni_fit
from .simulator import deadline


def run(name):
    torch = fit.torch = fit2.torch = omni_fit.torch = fit.gpu_lib()
    torch.set_num_threads(2)
    torch.manual_seed(191232)
    root = Path("runs") / name
    if not (root / "collect.json").exists() or (root / "res8_0.npz").exists():
        raise ValueError(name)
    raw = torch.as_tensor(
        np.load(root / "queries.npy", mmap_mode="c"), device="cuda"
    ).reshape(-1, 84)
    valid = raw[:, 83] > 0
    m = raw[valid & (raw[:, 48:51].abs().sum(1) == 0)]
    x = m[:, :52].clone()
    x[:, 5] += 1.0
    x[:, 51] = 1.0
    y = m[:, 65:79].contiguous()
    risk = torch.linalg.norm(
        x[:, 3:5] + torch.stack([x[:, 1], -x[:, 0]], 1) * 0.043, dim=1
    )
    summary = {
        "valid": int(valid.sum().item()),
        "stopping": len(x),
        "risk_above_06": int((risk > 0.06).sum().item()),
    }
    for key, idx in {
        "low": risk <= 0.06,
        "high": risk > 0.06,
        "large": risk > 0.12,
    }.items():
        summary[key] = torch.quantile(
            (y[idx] - m[idx, 51:65]).abs(), 0.95, dim=0
        ).tolist()
    del raw, m
    arr = Path("runs/omni02")
    d = torch.as_tensor(np.load(arr / "dither.npy", mmap_mode="c"), device="cuda")
    xp = d[(d[:, 51] > 0) & (d[:, 48:51].abs().sum(1) == 0)]
    yp = xp[:, 52:].contiguous()
    xp = xp[:, :52].contiguous()
    xp[:, 5] += 1.0
    fit.prepare(x[None, :128], False)
    t = time.monotonic()
    for model in (8, 9, 10, 11):
        scale = np.load(arr / f"omd{model - 6}.npz")["scales"]
        h = torch.tensor(scale, device="cuda")
        for j, (n, weight, edge) in enumerate(
            [(320, 1.0, False), (512, 0.45, True), (384, 3.0, True)]
        ):
            deadline()
            extra = risk > 0.07
            z = torch.cat((x, x[extra], x[extra])) if edge else x
            w = torch.cat((y, y[extra], y[extra])) if edge else y
            gains = fit2.local(
                (z, w, z * h), (xp, yp, xp * h), n, weight, 0.0001, scale
            )
            np.savez(root / f"res{model}_{j}.npz", idle=gains, scales=scale)
            print(model, j, n, len(z), time.monotonic() - t, flush=True)
    (root / "teacher.json").write_text(json.dumps(summary, indent=1))


if __name__ == "__main__":
    run(sys.argv[1])
