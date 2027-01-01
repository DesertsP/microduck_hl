"""Extract optional motion windows from local development traces. No simulator."""
import os
for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[key] = "1"

import argparse
import csv
import gzip
import hashlib
from io import TextIOWrapper
import json
from pathlib import Path

import numpy as np

from experiment01.score import angles, support, switches
from v2.check import read, require

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
ARCHIVE = ROOT / "v2/evidence"
Q09 = ("v2train", "v2wide")
REQUEST = {"short14": .14, "short20": .20, "short30": .30}
TURN = ("turnL", "turnR")


def digest(data):
    return hashlib.sha256(data).hexdigest()


def extract(batch, row):
    stem = "{seed}-{task}-{kind}-{stress}-code.npz".format(**row)
    with np.load(ROOT / "runs/terrain" / batch / "traces" / stem, allow_pickle=False) as f:
        y, aux = f["y"], f["aux"]
    n = row["ticks"]
    require(y.shape == (n + int(row["refused"]), 96) and aux.shape == (len(y), 4), stem)
    require(digest(y) == row["trajectory"] and np.isfinite(aux).all(), stem)
    # In the refusal row the simulator has not advanced. It has no physical pose.
    y, aux = y[:n], aux[:n]
    require(abs(float(aux[:, 2].mean()) - row["power_proxy"]) < 1e-12, "effort mismatch")
    kind, name = row["kind"], row["task"]
    end = 250 if name in REQUEST else 310
    require(name in REQUEST or name in TURN, name)
    require(n > 50, "ended before movement")
    j = min(n, end)
    active = n >= end
    tilt, yaw = angles(y)
    xy = y[:, 0] + 1j * y[:, 1]
    body = np.diff(xy) * np.exp(-.5j * (yaw[1:] + yaw[:-1]))
    world_dx = float(xy[j - 1].real - xy[49].real)
    if name in REQUEST and n == 350:
        require(abs(row["dx"] - world_dx) < 1e-12, "incorrect window")
    travel = body[49:j - 1].sum()
    stop = abs(xy[end:] - xy[end - 1]).max() if n > end else None
    if row["stop_mm"] is not None:
        require(stop is not None and abs(row["stop_mm"] - 1000 * stop) < 1e-9, "braking")
    arrived = steps = crossing = None
    if kind in ("enter", "exit"):
        loaded = y[:, 7:9] > .2
        dst = aux[:, :2] > .5
        if kind == "exit":
            dst = ~dst
        a, b = (loaded & ~dst).any(1), (loaded & dst).any(1)
        origin = np.flatnonzero(a)
        arrival = np.flatnonzero(b & (np.arange(n) > (origin[0] if len(origin) else n)))
        arrived = int(bool(len(arrival)))
        steps = switches(support(y)[arrival[0]:]) if arrived else 0
        crossing = int(bool(row["success"] and steps and b[-1] and not a[-1]))
    # Only availability diagnostics use intermediate frames. A stopped or
    # truncated episode is never extrapolated to a nominal trajectory.
    return {
        "seed": row["seed"], "task": name, "kind": kind, "stress": row["stress"],
        "trajectory": row["trajectory"], "active_frames": j - 50,
        "world_dx_m": world_dx, "forward_m": travel.real, "side_m": travel.imag,
        "move_tilt_deg": tilt[50:j].max(), "move_load": aux[50:j, 2].mean(),
        "move_finished": int(active),
        "at_stop_tilt_deg": tilt[end - 1] if active else None,
        "last_400ms_forward_mps": body[end - 21:end - 1].real.sum() / .4 if active else None,
        "after_1s_forward_mps": body[99:end - 1].real.sum() / ((end - 100) * .02) if active else None,
        "stop_window_m": stop,
        "stop_tilt_deg": tilt[end:].max() if n > end else None,
        "stop_load": aux[end:, 2].mean() if n > end else None,
        "ordered": arrived, "after_steps": steps, "cross_complete": crossing,
    }


def export(folder):
    folder.mkdir(parents=True, exist_ok=False)
    path = folder / "windows.csv.gz"
    info = {"stats": {}, "rows": 0}
    with (path.open("xb") as raw, gzip.GzipFile(filename="", mode="wb", fileobj=raw,
                                                compresslevel=4, mtime=0) as packed,
          TextIOWrapper(packed, encoding="utf8", newline="") as writer):
        for name in Q09:
            _, groups, end = read(ARCHIVE / name)
            info["stats"][name] = end["sha256"]
            for k, group in groups.items():
                require(9610000 <= k[0] < 9650000, "development only")
                rec = extract(name, group["code"])
                if not info["rows"]:
                    table = csv.DictWriter(writer, list(rec), lineterminator="\n")
                    table.writeheader()
                table.writerow({k: format(v, ".10g") if isinstance(v, (float, np.floating)) else v
                                for k, v in rec.items()})
                info["rows"] += 1
                if info["rows"] % 1000 == 0:
                    print(info["rows"], "verified", flush=True)
    info["sha256"] = digest(path.read_bytes())
    (folder / "source.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf8", newline="\n")
    print(info, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    export(parser.parse_args().out)
