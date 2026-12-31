"""Offline linear system identification. Prioritize transitions under jitter.
Run against isolated development logs. No models or policy checkpoints imported.
"""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import json
import sys
import time
from pathlib import Path

import numpy as np

from . import fit, fit2, omni_fit
from .simulator import deadline


def run(name):
    root = Path("runs") / name
    root.mkdir(exist_ok=False)
    t = time.monotonic()
    torch = fit.torch = fit2.torch = omni_fit.torch = fit.gpu_lib()
    torch.set_num_threads(1)
    torch.manual_seed(549764)

    def get(x):
        return torch.as_tensor(np.load(Path("runs") / x, mmap_mode="c"), device="cuda")

    a = get("omni02/data.npy")
    b = get("omni02/dither.npy")
    d = get("rescue01/queries.npy").reshape(-1, 84)
    fit.prepare(a[:10], True)
    # Emphasize turn entry, reversal and braking. Duplicate only training rows.
    configs = [
        (8, 1248, 1.2, 0.00010, 1, 1.0, 1.0),
        (8, 1536, 0.8, 0.00013, 2, 1.22, 1.0),
        (11, 1248, 1.0, 0.00014, 1, 1.0, 1.0),
        (11, 1536, 2.1, 0.00009, 2, 0.87, 1.05),
        (8, 1536, 2.5, 0.00009, 2, 0.9, 0.76),
        (11, 1024, 1.7, 0.00017, 2, 1.2, 1.20),
        (8, 960, 3.7, 0.00008, 1, 1.15, 0.9),
        (11, 1280, 0.6, 0.00009, 2, 1.0, 0.9),
    ]
    rows = []
    for motion in [True, False]:
        x, y, xp, yp = omni_fit.select(a, b, motion)
        take = (d[:, 83] > 0) & ((d[:, 48:51].abs().sum(1) > 0) == motion)
        v = d[take, :52].clone()
        v[:, 51] = 1.0
        v[:, 5] += 1.0
        w = d[take, 65:79].contiguous()
        risky = (torch.linalg.norm(v[:, 3:5], dim=1) > 0.065) | (
            torch.linalg.norm(v[:, :2], dim=1) > 1.15
        )
        if motion:
            # Include real initial and post-reversal histories without inverse
            # command rescaling. Their labels were queried at the stored command.
            join = v[:, 48:51].abs().sum(1) > 0.04
            risky &= join
        print(
            "data", motion, len(x), len(xp), len(v), int(risky.sum().item()), flush=True
        )
        for j, (idx, m, weight, reg, times, att, prev) in enumerate(configs):
            deadline()
            scale = np.load(f"runs/omni02/omd{idx - 6}.npz")["scales"]
            scale[:6] *= att
            scale[34:48] *= prev
            h = torch.as_tensor(scale, device="cuda")
            # Dithered samples remain a separate set so perturbations do not
            # dictate the representative operating states.
            z = torch.cat([x, v] + [v[risky]] * times, dim=0)
            target = torch.cat([y, w] + [w[risky]] * times, dim=0)
            bins = m if motion else 448
            gains = fit2.local(
                (z, target, z * h), (xp, yp, xp * h), bins, weight, reg, scale
            )
            label = "walk" if motion else "idle"
            np.savez(root / f"{label}{j}.npz", scales=scale, gains=gains)
            rows.append([label, j, len(z), len(xp), *configs[j], time.monotonic() - t])
            print(
                label,
                j,
                int(time.monotonic() - t),
                round(torch.cuda.max_memory_allocated() / 1e9, 2),
                flush=True,
            )
            del z, target, gains
        del x, y, xp, yp, v, w
    (root / "fit.json").write_text(json.dumps(rows))


if __name__ == "__main__":
    run(sys.argv[1])
