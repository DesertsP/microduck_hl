"""Summarize m02/m03 real-robot sysid telemetry recordings (stdlib-compatible math)."""

from __future__ import annotations

import gzip
import hashlib
import json
import math
from pathlib import Path
from statistics import mean
from typing import Any

from ..paths import sysid_dir

FIELD_FILES: dict[str, str] = {
    "m02": "20270102T081436Z-unknown-18446a06/samples.jsonl.gz",
    "m03": "20270102T083451Z-unknown-5e1ca1bd/partial.jsonl.gz",
}


def _component_angle_deg(component: float) -> float:
    return math.degrees(math.asin(max(-1.0, min(component, 1.0))))


def summarize_recording(
    version: str,
    rel_file: str,
    *,
    root: Path | None = None,
) -> dict[str, Any]:
    """Extract upright-approach pitch windows and tail frames from a hardware sysid recording."""
    base = root or sysid_dir()
    path = base / rel_file
    with gzip.open(path) as stream:
        packets = list(map(json.loads, stream))
    frames = [x for x in packets if x["kind"] == "frame"]
    if not all(x["seq"] == i for i, x in enumerate(frames)):
        raise ValueError(f"Non-contiguous frame sequence in {path}")
    b = [x["data"] for x in frames]
    status = [x["data"] for x in packets if x.get("method") == "robot.zeroStatus"]
    if {x["build"] for x in status} != {"mdfusion-" + version}:
        raise ValueError(f"Unexpected build ID in {path}")
    g = [x["safety"]["gravity"] for x in b]
    z = [row[2] for row in g]
    pitch = [_component_angle_deg(row[0]) for row in g]
    windows: list[dict[str, Any]] = []
    for i in range(100, len(b) - 99):
        if not (z[i] < -0.94 <= z[i - 1] and max(z[i - 100 : i]) > -0.5 and max(z[i : i + 35]) < -0.8):
            continue
        block = b[i : i + 100]
        windows.append(
            {
                "frame": i,
                "back_400ms": round(-min(pitch[i : i + 20]), 3),
                "back_1400ms": round(-min(pitch[i : i + 70]), 3),
                "fallen_frames": sum(x["safety"]["fallen"] for x in block),
                "limp_frames": sum(x["safety"]["limp"] for x in block),
                "command_abs_max": {
                    k: max(abs(v) for x in block for v in x["move"][k])
                    for k in ("requested", "applied")
                },
            }
        )
    result: dict[str, Any] = {
        "file": rel_file,
        "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "frames": len(b),
        "seconds": round((b[-1]["t_ns"] - b[0]["t_ns"]) / 1e9, 3),
        "end_packet": packets[-1]["kind"] == "end",
        "last_sampled_rise": {
            k: status[-1]["rise"][k] for k in ("attempts", "completed", "writes")
        },
        "windows": windows,
        "mean_back_400ms": round(mean(float(x["back_400ms"]) for x in windows), 3),
    }
    if version == "m03":
        result["tail"] = [
            {
                "frame": i,
                "pitch": round(pitch[i], 2),
                "lateral": round(_component_angle_deg(g[i][1]), 2),
                "requested": b[i]["move"]["requested"],
                "applied": b[i]["move"]["applied"],
            }
            for i in range(5129, len(b))
        ]
    return result


def compare_field_recordings(*, root: Path | None = None) -> dict[str, Any]:
    """Recompute the full m02 vs m03 hardware comparison summary."""
    return {v: summarize_recording(v, rel, root=root) for v, rel in FIELD_FILES.items()}
