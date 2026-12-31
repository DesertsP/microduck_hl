"""CUDA least squares with separately weighted perturbed observations."""

import time
from pathlib import Path

import numpy as np

from . import fit
from .simulator import deadline


def local(samples, perturb, bins, amount, reg, scale, iterate=18):
    x, y, phase = samples
    xp, yp, p_phase = perturb
    centers = fit.partition(phase, bins, iterate)
    clusters = []
    for g in centers.split(16):
        deadline()

        def mat(a, b, c, n, g=g):
            idx = (
                (c.square().sum(1)[None] - 2 * g @ c.T)
                .topk(n, largest=False, sorted=False)
                .indices
            )
            xx, yy = a[idx].double(), b[idx].double()
            return xx.transpose(1, 2) @ xx / n, xx.transpose(1, 2) @ yy / n

        gram0, cross0 = mat(x, y, phase, 10000)
        gram1, cross1 = mat(xp, yp, p_phase, 5000)
        ridge = torch.diag(1 / (fit.gain_scale.double() ** 2))
        ridge[-1, -1] = 1e-6
        gains = torch.linalg.solve(
            gram0 + amount * gram1 + reg * ridge, cross0 + amount * cross1
        )
        clusters.append(torch.cat([g, gains.flatten(1)], dim=1))
    return torch.cat(clusters).cpu().numpy()


if __name__ == "__main__":
    t = time.monotonic()
    torch = fit.torch = fit.gpu_lib()
    torch.manual_seed(1021)
    torch.set_num_threads(2)
    path = Path("runs/teach-40000")
    data = torch.as_tensor(np.load(path / "data.npy", mmap_mode="c"), device="cuda")
    other = torch.as_tensor(np.load(path / "dither.npy", mmap_mode="c"), device="cuda")
    print(torch.cuda.get_device_name(), flush=True)
    for m, amount, reg in [
        (128, 0.2, 0.0001),
        (256, 0.4, 0.0001),
        (320, 0.8, 0.0001),
        (512, 1.5, 0.0001),
        (384, 0.12, 0.0001),
        (480, 0.0, 0.01),
    ]:
        arrays = {}
        for which, n in [(True, m), (False, max(48, m // 3))]:
            samples, scales = fit.prepare(data, which)
            part = other[(other[:, 48] > 0) == which]
            xx = part[:, :52].contiguous()
            xx[:, 5] += 1
            phases = xx * torch.as_tensor(scales, device="cuda")
            choice = (xx, part[:, 52:].contiguous(), phases)
            arrays["walk" if which else "idle"] = local(
                samples, choice, n, amount, reg, scales
            )
            del samples, part, xx, phases, choice
        np.savez(path / f"rob{m}.npz", scales=scales, **arrays)
        print(
            m, time.monotonic() - t, torch.cuda.max_memory_allocated() / 1e6, flush=True
        )
