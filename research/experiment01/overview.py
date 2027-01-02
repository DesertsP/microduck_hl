"""Reduced panel summaries preserving seeds of every failed startup."""

import json
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np


def loads():
    data = defaultdict(list)
    keys = set()
    for run in ("load01", "load01b"):
        for line in Path("runs", run, "stats.jsonl").read_text().splitlines():
            r = json.loads(line)
            item = r["seed"], r["name"], r["case"]
            if item in keys:
                raise ValueError(item)
            keys.add(item)
            data[r["name"] + "/" + r["case"]].append(r)
    assert (
        len(keys) == 960
        and len(data) == 20
        and all(len(a) == 48 for a in data.values())
    )
    out = {}
    for k, a in data.items():
        vals = np.array(
            [
                [
                    r["slip"],
                    max(r["foot_max"]),
                    sum(r["load_switches"]),
                    max(r["rms"]),
                    max(r["peak_loss"]),
                    r["tilt"],
                    r["peak_displacement"],
                    r["max_delta"],
                    r["quiet_command_rms"],
                    max(r["push_path"]),
                    max(r["quiet_path"]),
                ]
                for r in a
            ]
        )
        out[k] = {
            "n": len(a),
            "passed": sum(r["success"] for r in a),
            "failure": Counter(s for r in a for s in r["hard"] + r["errors"]),
            "measures": dict(
                zip(
                    [
                        "slip",
                        "max_foot",
                        "switches",
                        "max_rms",
                        "peak_loss",
                        "tilt",
                        "displacement",
                        "max_jump",
                        "quiet_rms",
                        "disturbed_path",
                        "quiet_path",
                    ],
                    np.percentile(vals, [50, 95, 100], axis=0).T.round(7).tolist(),
                    strict=True,
                )
            ),
        }
    return out


def launch():
    groups = defaultdict(list)
    for line in Path("runs/launch01/stats.jsonl").read_text().splitlines():
        r = json.loads(line)
        groups[r["name"]].append(r)
    report = {}
    assert len(groups) == 36
    for name, rows in groups.items():
        assert len(rows) == 3456
        info = {}
        for lag, imu in [(3, 0), (3, 1), (6, 0), (6, 1)]:
            v = [r for r in rows if r["lag"] == lag and r["imu"] == imu]
            assert len({r["seed"] for r in v}) == 864
            info[f"{lag}-{imu}"] = {
                "n": len(v),
                "success": sum(r["success"] for r in v),
                "hard": sum(r["hard"] for r in v),
                "failures": [r["seed"] for r in v if not r["success"]],
                "onset_frames": np.percentile(
                    [r["start"] + 1 for r in v if r["start"] is not None], [50, 95, 100]
                ).tolist(),
            }
        report[name] = info
    return report


if __name__ == "__main__":
    for func in (loads, launch):
        data = func()
        Path(f"experiment01/evidence/{func.__name__}.json").write_text(
            json.dumps(data, indent=1) + "\n", newline="\n"
        )
        print(func.__name__, len(data))
