"""Offline CUDA fitting only. Joint feedback maps, no network inference or weights."""

import json, time, sys
from pathlib import Path
import numpy as np
from . import fit, fit2
from .simulator import deadline


def run(key, batch):
    root = Path("runs") / key
    root.mkdir(exist_ok=False)
    src = Path("runs") / batch
    rows = json.loads((src / "collect.json").read_bytes())
    torch = fit.torch = fit2.torch = fit.gpu_lib()
    torch.manual_seed(13089)
    torch.set_num_threads(1)
    a = torch.as_tensor(np.load(src / "samples.npy", mmap_mode="c"), device="cuda")
    d = torch.as_tensor(np.load("runs/omni02/dither.npy", mmap_mode="c"), device="cuda")
    v = d[(d[:, 51] > 0) & (d[:, 48:51].abs().sum(1) == 0)]
    xp = v[:, :52].contiguous()
    xp[:, 5] += 1.0
    yp = v[:, 52:].contiguous()
    mask = torch.tensor([r[1] == "kick" for r in rows], device="cuda")
    fit.prepare(a[:3, :, :52], False)
    t = time.monotonic()
    info = []
    for group, select in (("joint", a), ("kick", a[mask]), ("stop", a[~mask])):
        v = select.reshape(-1, 66)
        v = v[v[:, 51] > 0]
        x = v[:, :52].contiguous()
        x[:, 5] += 1.0
        y = v[:, 52:].contiguous()
        for j, (model, n, weight, extra) in enumerate(
            [
                (11, 256, 0.12, 1.0),
                (8, 448, 0.45, 1.0),
                (11, 384, 0.09, 1.6),
                (8, 256, 1.0, 1.4),
            ]
        ):
            deadline()
            scales = np.load("runs/omni02/omd" + str(model - 6) + ".npz")["scales"]
            scales[:6] *= extra
            h = torch.as_tensor(scales, device="cuda")
            gains = fit2.local(
                (x, y, x * h), (xp, yp, xp * h), n, weight, 0.0001, scales
            )
            np.savez(root / f"{group}{j}.npz", scales=scales, idle=gains)
            info.append(
                dict(
                    name=group + str(j),
                    n=n,
                    weight=weight,
                    rows=len(x),
                    peak=torch.cuda.max_memory_allocated(),
                    seconds=time.monotonic() - t,
                )
            )
            print(info[-1], flush=True)
    (root / "fit.json").write_text(json.dumps(info))


if __name__ == "__main__":
    run(*sys.argv[1:])
