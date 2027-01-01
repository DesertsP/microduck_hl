"""Increase phase resolution near starts and stops. Sensitivity-weighted lookup coordinates."""

import time
from pathlib import Path

import numpy as np

from . import fit, fit2
from .simulator import deadline


def prepare(data, other, which, kind):
    (x, y, _), base = fit.prepare(data, which)
    part = other[(other[:, 48] > 0) == which]
    xp = part[:, :52].contiguous()
    xp[:, 5] += 1
    yp = part[:, 52:].contiguous()
    scale = torch.as_tensor(base, device="cuda")
    if kind == 1:
        scale[:6] *= 2.0
        scale[6:20] *= 1.85
        scale[20:34] *= 1.4
    elif kind == 2:
        # Estimate average input sensitivity from local slopes on perturbed samples.
        n = min(len(xp), len(x))
        delta = xp[:n] - x[:n]
        response = yp[:n] - y[:n]
        g = torch.linalg.solve(
            (delta.T @ delta) + 0.01 * torch.eye(52, device="cuda"), delta.T @ response
        )
        slope = g.norm(dim=1)
        scale[:48] = 0.5 * scale[:48] + 0.6 * slope[:48] / slope[34:48].mean()
        scale[5] = 0.0
    elif kind == 3:
        scale[:6] *= 3.6
        scale[6:20] *= 1.5
        scale[20:34] *= 1.35
        scale[48:51] *= 1.4
    elif kind == 4:
        scale[:6] *= 1.5
        scale[6:20] *= 1.3
        scale[34:48] *= 0.8
        scale[48:51] *= 0.5
    return (x, y, x * scale), (xp, yp, xp * scale), scale


def models():
    # Each part is fitted once per experiment, shared across workers.
    return [
        (512, 1.0, 1),
        (512, 1.0, 2),
        (512, 1.0, 3),
        (512, 1.0, 4),
        (800, 1.0, 0),
        (800, 1.0, 1),
        (800, 1.0, 2),
        (800, 1.0, 3),
        (800, 1.0, 4),
        (480, 5.0, 1),
        (480, 5.0, 2),
        (480, 5.0, 3),
    ]


if __name__ == "__main__":
    t = time.monotonic()
    torch = fit.torch = fit2.torch = fit.gpu_lib()
    torch.manual_seed(2027)
    torch.set_num_threads(2)
    path = Path("runs/teach-40000")
    data = torch.as_tensor(np.load(path / "data.npy", mmap_mode="c"), device="cuda")
    other = torch.as_tensor(np.load(path / "dither.npy", mmap_mode="c"), device="cuda")
    print(torch.cuda.get_device_name(), flush=True)
    for ix, (m, amount, kind) in enumerate(models()):
        deadline()
        arrays = {}
        for which, n in [(True, m), (False, m // 2)]:
            samples, choice, scale = prepare(data, other, which, kind)
            if which:
                scales = scale.cpu().numpy()
            else:
                scale = torch.as_tensor(scales, device="cuda")
                samples = (*samples[:2], samples[0] * scale)
                choice = (*choice[:2], choice[0] * scale)
            arrays["walk" if which else "idle"] = fit2.local(
                samples, choice, n, amount, 0.0001, scales
            )
            del samples, choice
        np.savez(path / f"sen{ix}.npz", scales=scales, **arrays)
        print(
            ix,
            time.monotonic() - t,
            torch.cuda.max_memory_allocated() / 1e6,
            flush=True,
        )
