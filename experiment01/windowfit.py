"""Compare odometry calibration horizons on disjoint virtual machines."""

import json
import sys
import time
from pathlib import Path

import numpy as np

from . import observe_fit as old
from .fit import gpu_lib
from .simulator import deadline


def prepare(z, t, kind, n):
    wy, wz, gy, gz = z[:, :, 1], z[:, :, 2], z[:, :, 4], z[:, :, 5]
    rate = -(wy * gy + wz * gz) / (gy**2 + gz**2).clamp(0.6, 1.4)
    t[:, :, 2] -= rate
    if kind < 3:
        fea, scale = old.columns(z, kind)
    else:
        from .contacts import features

        fea, scale = features(torch, z, kind)
    return fea[:, 100:], t[:, 100:], scale


def agg(f, t, n):
    m = f.shape[-1]
    a = f.reshape(-1, n, m)
    w = torch.hann_window(n, periodic=False, device="cuda")
    w /= w.sum()
    u, v = torch.triu_indices(m, m, device="cuda")
    q = a.transpose(1, 2) @ (a * w[:, None])
    return torch.cat([w @ a, q[:, u, v]], axis=1), w @ t.reshape(-1, n, 3)


def fit(folder, dest, kind):
    wins = [30, 60, 100, 150, 300, 600] if kind < 3 else [300]

    def read(i):
        with np.load(folder / f"b{i}.npz") as data:
            return prepare(
                torch.tensor(data["obs"], device="cuda"),
                torch.tensor(data["labels"], device="cuda"),
                kind,
                None,
            )

    nfiles = len(list(folder.glob("b*.npz")))
    cut = int(nfiles * 0.8)
    sets = []
    for j in range(cut, nfiles):
        f, t, scale = read(j)
        sets.append(agg(f, t, 300))
    test = torch.cat([x[0] for x in sets]).double()
    target = torch.cat([x[1] for x in sets]).double()
    stats = []
    for win in wins:
        t0 = time.monotonic()
        gram = 0.0
        rhs = 0.0
        count = 0
        for j in range(cut):
            deadline()
            f, t, _sc = read(j)
            x, y = agg(f, t, win)
            count += len(x)
            x = torch.cat([torch.ones_like(x[:, :1]), x], 1)
            # Accumulate normalized moments with matrix multiplication on GPU.
            gram = gram + (x.T @ x).double()
            rhs = rhs + (x.T @ y).double()
        gram /= count
        rhs /= count
        mu = gram[0, 1:]
        tc = rhs[0]
        gram = gram[1:, 1:] - mu[:, None] * mu[None, :]
        std = gram.diag().clamp_min(0.005**2).sqrt()
        gram = gram / std[:, None] / std[None, :]
        rhs = (rhs[1:] - mu[:, None] * tc) / std[:, None]
        results = []
        for reg in (0.1, 0.03, 0.01, 0.003, 0.001, 0.0003, 0.0001, 0.00003, 0.00001):
            mat = gram + torch.eye(len(std), device="cuda", dtype=gram.dtype) * reg
            if int(torch.linalg.cholesky_ex(mat).info):
                continue
            coef = torch.linalg.solve(mat, rhs) / std[:, None]
            bias = tc - mu @ coef
            err = (test @ coef + bias - target).reshape(-1, 4, 3)
            avg = err.mean(1)
            overall = avg.square().mean(0).sqrt().tolist()
            corr = torch.corrcoef(err[:, :, 2].T)
            result = {
                "kind": kind,
                "win": win,
                "reg": reg,
                "rmse": overall,
                "raw": err.square().mean((0, 1)).sqrt().tolist(),
                "corr": float((corr.sum() - 4) / 12),
                "n": count,
                "valid": len(avg),
            }
            results.append(result)
            np.savez(
                dest / f"coef{kind}_{win}-{reg}.npz",
                scale=scale,
                bias=bias.cpu().numpy(),
                coef=coef.cpu().numpy(),
            )
        stats.extend(results)
        if results:
            print(
                min(results, key=lambda r: r["rmse"][2]),
                round(time.monotonic() - t0, 2),
                flush=True,
            )
        (dest / f"stats{kind}.json").write_text(json.dumps(stats, indent=1))


if __name__ == "__main__":
    torch = old.torch = gpu_lib()
    torch.set_num_threads(2)
    dest = Path("runs") / sys.argv[1]
    dest.mkdir(exist_ok=False)
    for k in list(map(int, sys.argv[3:])) or [0, 1, 2]:
        fit(Path("runs") / sys.argv[2], dest, k)
