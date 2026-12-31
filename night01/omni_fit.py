"""GPU least-squares identification of body-velocity scheduled linear gains."""

import sys
import time
from pathlib import Path

import numpy as np

from . import fit, fit2


def select(table, other, which):
    prev = torch.zeros_like(table[:, :, 34:48])
    prev[:, 1:] = table[:, :-1, 34:48]
    flat = table.reshape(-1, 52)
    valid = (flat[:, 51] > 0) & ((flat[:, 48:51].abs().sum(1) > 0) == which)
    x = torch.cat([flat[:, :34], prev.reshape(-1, 14), flat[:, 48:52]], 1)[valid]
    x[:, 5] += 1
    y = flat[valid, 34:48]
    pert = other[(other[:, 51] > 0) & ((other[:, 48:51].abs().sum(1) > 0) == which)]
    xp = pert[:, :52].contiguous()
    xp[:, 5] += 1
    yp = pert[:, 52:].contiguous()
    return x, y, xp, yp


def run(folder, variants=None):
    global torch
    torch = fit.torch = fit2.torch = fit.gpu_lib()
    torch.manual_seed(8503)
    torch.set_num_threads(2)
    root = Path("runs") / folder
    data = torch.as_tensor(np.load(root / "data.npy", mmap_mode="c"), device="cuda")
    other = torch.as_tensor(np.load(root / "dither.npy", mmap_mode="c"), device="cuda")
    _, sc = fit.prepare(data[:10], True)
    variants = variants or [
        (800, 1, 1.0, 1.0),
        (1024, 3, 1.0, 1.0),
        (1440, 1, 1.5, 1.0),
        (768, 3, 5.0, 1.0),
        (1280, 3, 2.0, 1.55),
        (1536, 3, 1.0, 0.65),
    ]
    t = time.monotonic()
    for i, (m, k, amount, factor) in enumerate(variants):
        scale = sc.copy()
        scale[:6] *= 2.0 if k == 1 else 3.6
        scale[6:20] *= 1.85 if k == 1 else 1.5
        scale[20:34] *= 1.4
        scale[48:51] *= factor * (1.0 if k == 1 else 1.4)
        h = torch.tensor(scale, device="cuda")
        out = {}
        for which, bins in [(False, 320), (True, m)]:
            x, y, xp, yp = select(data, other, which)
            out["walk" if which else "idle"] = fit2.local(
                (x, y, x * h), (xp, yp, xp * h), bins, amount, 0.0001, scale
            )
            del x, y, xp, yp
        np.savez(root / f"omd{i}.npz", scales=scale, **out)
        print(
            i,
            m,
            round(time.monotonic() - t, 2),
            round(torch.cuda.max_memory_allocated() / 1e9, 2),
            flush=True,
        )


if __name__ == "__main__":
    run(sys.argv[1])
