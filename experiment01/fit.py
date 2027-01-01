"""Offline nearest operating-point identification. No ONNX parameters are read.
Fit multivariable affine feedback laws in neighborhoods of observed gait states.
k-means partitions the observed state space. Use independent ridge regressions.
"""

import os
import sys
import time
from pathlib import Path

import numpy as np

from .simulator import deadline


def gpu_lib():
    try:
        import torch
    except ImportError:
        base = Path(os.environ["LOCALAPPDATA"]) / "uv/cache/archive-v0"
        for n, v in [("typing_extensions", ""), ("torch", "2.10.0+cu128")]:
            for info in sorted(base.glob(f"*/{n}-{v}*.dist-info")):
                if (
                    n == "torch"
                    and "cp312-cp312-win_amd64" not in (info / "WHEEL").read_text()
                ):
                    continue
                sys.path.insert(0, str(info.parent))
                break
        import torch
    return torch


def partition(x, m, rounds=24):
    z = x[:: max(1, len(x) // 120000)].contiguous()
    centers = z[torch.randperm(len(z), device=z.device)[:m]].clone()
    for _ in range(rounds):
        d = torch.cdist(z, centers)
        idx = d.argmin(1)
        reps = torch.bincount(idx, minlength=m)
        sums = torch.zeros_like(centers).index_add_(0, idx, z)
        centers = torch.where(
            (reps > 0)[:, None], sums / reps[:, None].clamp_min(1), centers
        )
    return centers


def identify(data, m, count, ridge):
    # X = gyro + gravity + measured joint state + last requested action + command + intercept.
    # Each neighborhood has a constant gain matrix and trim vector.
    x, y, phase = data
    deadline()
    centers = partition(phase, m)
    norms = (phase**2).sum(1)
    grams = []
    cross = []
    squares = []
    for group in centers.split(24):
        dis = norms[None] - 2 * group @ phase.T
        idx = dis.topk(count, largest=False, sorted=False).indices
        xx = x[idx].double()
        yy = y[idx].double()
        grams.append(xx.transpose(1, 2) @ xx)
        cross.append(xx.transpose(1, 2) @ yy)
        squares.append((yy * yy).sum((1, 2)))
    gram = torch.cat(grams)
    cross = torch.cat(cross)
    target = torch.cat(squares)
    reg = torch.diag(1 / (gain_scale.double() ** 2))
    reg[-1, -1] = 1.0e-5
    gains = torch.linalg.solve(gram + reg * ridge * count, cross)
    rss = (
        target - 2 * (gains * cross).sum((1, 2)) + (gains * (gram @ gains)).sum((1, 2))
    )
    print(
        "bins, neighbors, median residual",
        m,
        count,
        round((rss.median() / count / 14).sqrt().item(), 6),
        flush=True,
    )
    return centers.cpu().numpy(), gains.cpu().numpy()


def prepare(table, which):
    global gain_scale
    prev = torch.zeros_like(table[:, :, 34:48])
    prev[:, 1:] = table[:, :-1, 34:48]
    flat = table.reshape(-1, 52)
    valid = (flat[:, 51] > 0) & ((flat[:, 48] > 0) == which)
    xx = torch.cat([flat[:, :34], prev.reshape(-1, 14), flat[:, 48:52]], dim=1)[valid]
    yy = flat[valid, 34:48]
    xx[:, 5] += 1  # gravity relative to vertical
    gain_scale = torch.tensor(
        [1.5] * 3
        + [18.0] * 3
        + [6.0] * 14
        + [0.2] * 14
        + [3.0] * 14
        + [8.0, 14.0, 1.4, 1.0],
        device=xx.device,
    )
    # Folding the gait phase with measured state avoids a clock or teacher at runtime.
    scales = torch.tensor(
        [0.055, 0.055, 0.035, 1.0, 1.0, 0.0]
        + [0.42] * 14
        + [0.009] * 14
        + [1.0] * 14
        + [0.65, 0.7, 0.13, 0.0],
        device=xx.device,
    )
    return (xx, yy, xx * scales), scales.cpu().numpy()


if __name__ == "__main__":
    t = time.monotonic()
    torch = gpu_lib()
    torch.manual_seed(881)
    torch.set_num_threads(2)
    print(torch.__version__, torch.cuda.get_device_name(), flush=True)
    source = Path(sys.argv[1])
    data = torch.as_tensor(np.load(source / "data.npy", mmap_mode="c"), device="cuda")
    for m, count, reg in [
        (48, 18000, 0.00025),
        (128, 16000, 0.00015),
        (256, 12000, 0.00028),
        (320, 8000, 0.00006),
    ]:
        arrays = {}
        for which, n in [(True, m), (False, max(16, m // 4))]:
            samples, scales = prepare(data, which)
            ctr, g = identify(samples, n, count, reg)
            arrays["walk" if which else "idle"] = np.column_stack(
                [ctr, g.reshape(n, -1)]
            )
            del samples
        np.savez(source / f"map{m}.npz", scales=scales, **arrays)
        print(
            "elapsed",
            time.monotonic() - t,
            "max MB",
            torch.cuda.max_memory_allocated() / 1e6,
            flush=True,
        )
