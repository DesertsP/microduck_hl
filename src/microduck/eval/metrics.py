"""Kinematics, gait alternation, percentile, and paired-comparison helpers."""

from __future__ import annotations

from collections.abc import Iterable, Sequence
from statistics import median, quantiles

import numpy as np


def extract_tilt_yaw(qpos_xyzw: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Compute body tilt (deg) and yaw (rad) from ``[x, y, z, qw, qx, qy, qz]`` rows."""
    arr = np.asarray(qpos_xyzw, dtype=float)
    qw, qx, qy, qz = arr[..., 3], arr[..., 4], arr[..., 5], arr[..., 6]
    tilt_deg = np.degrees(np.arccos(np.clip(1.0 - 2.0 * (qx * qx + qy * qy), -1.0, 1.0)))
    yaw_rad = np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return tilt_deg, yaw_rad


def count_gait_alternations(
    left_forces: Sequence[float] | np.ndarray,
    right_forces: Sequence[float] | np.ndarray,
    *,
    stance_n: float = 1.0,
    swing_n: float = 0.2,
) -> int:
    """Count single-support foot alternations requiring two consecutive matching samples."""
    last = prev = changes = 0
    for lf, rf in zip(left_forces, right_forces, strict=True):
        if lf > stance_n and rf < swing_n:
            side = 1
        elif rf > stance_n and lf < swing_n:
            side = -1
        else:
            side = 0
        if side and side == prev and side != last:
            changes += int(last != 0)
            last = side
        prev = side
    return changes


def p95_mm(values_meters: Iterable[float]) -> float:
    """Inclusive 95th percentile converted from meters to millimeters (rounded to 3 decimals)."""
    seq = list(values_meters)
    if not seq:
        raise ValueError("Cannot compute P95 of an empty sequence")
    return round(1000.0 * quantiles(seq, n=100, method="inclusive")[94], 3)


def summarize_paired_deltas(
    candidate_values: Sequence[float],
    baseline_values: Sequence[float],
) -> dict[str, float | int | None]:
    """Summarize paired ``candidate - baseline`` deltas across matched trials."""
    if len(candidate_values) != len(baseline_values):
        raise ValueError("Paired sequences must have identical lengths")
    if not candidate_values:
        return {"n": 0, "median_delta": None, "candidate_lower": 0, "baseline_lower": 0}
    deltas = [c - b for c, b in zip(candidate_values, baseline_values, strict=True)]
    return {
        "n": len(deltas),
        "median_delta": float(median(deltas)),
        "candidate_lower": sum(d < 0 for d in deltas),
        "baseline_lower": sum(d > 0 for d in deltas),
    }
