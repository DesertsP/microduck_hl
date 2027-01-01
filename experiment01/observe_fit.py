"""GPU calibration of a quadratic dead-reckoning correction.

We fit signed displacement error per window rather than per-step truth. A
smoothed loss suppresses endpoint transients. No learned neural features.
"""

import json
import sys
import time
from pathlib import Path

import numpy as np

from .fit import gpu_lib
from .simulator import deadline


def columns(z, kind):
    # Units chosen to condition the regression. Each column is directly
    # available to the controller. Optional differencing is causal.
    scale = (
        [1.0, 1.0, 1.0, 20.0, 20.0, 40.0]
        + [5.0] * 14
        + [0.25] * 14
        + [4.0] * 14
        + [5.0]
    )
    delta = z - torch.roll(z, 1, 1)
    z[:, :, 5] += 1
    if kind == 1:
        z = torch.cat([z, delta[:, :, :3], delta[:, :, 20:34]], 2)
        scale += [0.7] * 3 + [0.2] * 14
    if kind == 2:
        z = torch.cat([z, delta[:, :, 0:3], delta[:, :, 20:34], delta[:, :, 34:48]], 2)
        scale += [0.7] * 3 + [0.2] * 14 + [6.0] * 14
    return z * torch.tensor(scale, device=z.device), scale


def moments(z, t, kind):
    # Smooth weighted means over 6s windows, four windows per 24s gait.
    wy, wz, gy, gz = z[:, :, 1], z[:, :, 2], z[:, :, 4], z[:, :, 5]
    nominal = -(wy * gy + wz * gz) / (gy**2 + gz**2).clamp(0.6, 1.4)
    t[:, :, 2] -= nominal
    zz, scale = columns(z, kind)
    a = zz[:, 100:].reshape(-1, 300, len(scale))
    y = t[:, 100:].reshape(-1, 300, 3)
    weights = torch.hann_window(300, periodic=False, device=z.device)
    weights = weights / weights.sum()
    mu = weights @ a
    q = a.transpose(1, 2) @ (a * weights[:, None])
    i, j = torch.triu_indices(len(scale), len(scale), device=z.device)
    return torch.cat([mu, q[:, i, j]], axis=1), weights @ y, scale


def fit(folder, kind):
    feat = []
    truth = []
    for path in sorted(folder.glob("b*.npz"), key=lambda x: int(x.stem[1:])):
        deadline()
        with np.load(path) as data:
            f, t, scale = moments(
                torch.tensor(data["obs"], device="cuda"),
                torch.tensor(data["labels"], device="cuda"),
                kind,
            )
            feat.append(f)
            truth.append(t)
    f = torch.cat(feat).double()
    t = torch.cat(truth).double()
    n = 4 * int(0.8 * len(t) / 4)
    avg = f[:n].mean(0)
    std = f[:n].std(0).clamp_min(0.005)
    norm = (f - avg) / std
    tc = t[:n].mean(0)
    gram = norm[:n].T @ norm[:n] / n
    rhs = norm[:n].T @ (t[:n] - tc) / n
    results = []
    for reg in (1.0e-1, 3.0e-2, 1.0e-2, 3.0e-3, 1.0e-3, 3.0e-4, 1.0e-4, 3.0e-5, 1.0e-5):
        weight = (
            torch.linalg.solve(
                gram + torch.eye(len(std), device="cuda", dtype=gram.dtype) * reg, rhs
            )
            / std[:, None]
        )
        const = tc - avg @ weight
        err = f[n:] @ weight + const - t[n:]
        res = err.reshape(-1, 4, 3).mean(1)
        y0 = t[n:].reshape(-1, 4, 3).mean(1)
        record = {
            "kind": kind,
            "reg": reg,
            "n": n,
            "valid": len(t) - n,
            "raw": y0.square().mean(0).sqrt().tolist(),
            "rmse": res.square().mean(0).sqrt().tolist(),
            "p95": torch.quantile(res.abs(), 0.95, dim=0).tolist(),
        }
        results.append(record)
        np.savez(
            folder / f"coef{kind}-{reg}.npz",
            coef=weight.cpu().numpy(),
            bias=const.cpu().numpy(),
            scale=scale,
        )
    print("fit", kind, min(results, key=lambda r: r["rmse"][2]), flush=True)
    return results


if __name__ == "__main__":
    torch = gpu_lib()
    torch.set_num_threads(2)
    folder = Path("runs") / sys.argv[1]
    t = time.monotonic()
    out = []
    for k in [0, 1, 2]:
        out.extend(fit(folder, k))
        (folder / "fit.json").write_text(json.dumps(out, indent=1))
        print(
            "elapsed",
            time.monotonic() - t,
            "vram",
            torch.cuda.max_memory_allocated(),
            flush=True,
        )
