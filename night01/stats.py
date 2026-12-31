"""Compact non-blind experiment summaries. Distances in metres, angles in degrees."""

import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np


def summary(src, keys):
    groups = defaultdict(list)
    with Path(src).open() as f:
        for line in f:
            row = json.loads(line)
            groups[tuple(row[k] for k in keys)].append(row)
    for key, rows in groups.items():
        metrics = {}
        for field in [
            "dx",
            "dy",
            "yaw",
            "stop",
            "tilt",
            "slip",
            "stop95",
            "peak_lateral",
            "yaw95",
            "peak_displacement",
            "recovered",
            "final_x",
            "final_y",
            "final_yaw",
            "prefix_ok",
        ]:
            vals = [r[field] for r in rows if field in r]
            if not vals:
                continue
            metrics[field] = np.round(
                [np.median(vals), np.percentile(np.abs(vals), 95)], 6
            ).tolist()
        yield dict(zip(keys, key)) | {
            "n": len(rows),
            "success": sum(r["success"] for r in rows),
            "hard": sum(bool(r["hard"]) for r in rows),
            "hard_types": dict(Counter(a for r in rows for a in r["hard"])),
            "errors": dict(Counter(a for r in rows for a in r["errors"])),
            "median_abs95": metrics,
        }


if __name__ == "__main__":
    src, dst, *keys = sys.argv[1:]
    result = list(summary(src, keys))
    Path(dst).write_text(json.dumps(result, indent=1) + "\n", newline="\n")
    for r in result:
        print(*[r[k] for k in keys], r["success"], r["n"], r["hard"], r["errors"])
