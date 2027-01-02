"""Unified trajectory scoring, omni-directional grading, and 10 m corridor rules."""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Any

import numpy as np


def support(y: np.ndarray) -> np.ndarray:
    """Identify sustained single-support stance side (+1 left, -1 right, 0 double/air)."""
    f = y[:, 7:9]
    contact = y[:, 9:11]
    side = (f[:, 0] > 1).astype(int) * (f[:, 1] < 0.2) - (f[:, 1] > 1).astype(int) * (
        f[:, 0] < 0.2
    )
    clear = ((side == 1) & (contact[:, 1] == 0)) | ((side == -1) & (contact[:, 0] == 0))
    active = (side[1:] == side[:-1]) & (clear[1:] | clear[:-1])
    return np.r_[0, np.where(active, side[1:], 0)]


def switches(side: np.ndarray) -> int:
    """Count single-support foot alternations."""
    active = side[side != 0]
    return int(np.count_nonzero(np.diff(active)))


def sliding(y: np.ndarray) -> float:
    """Maximum continuous loaded foot-sliding path length (m)."""
    loaded = y[:, 7:9] > 0.2
    paths = np.cumsum(y[:, 11:13] * loaded, axis=0)
    paths -= np.maximum.accumulate(np.where(loaded, 0.0, paths), axis=0)
    return float(np.max(paths))


def angles(y: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Compute body tilt (deg) and unwrapped yaw (rad) from 96-column C engine trace."""
    w, x, r, z = y[:, 3:7].T
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (x * x + r * r), -1, 1)))
    yaw = np.unwrap(np.arctan2(2 * (w * z + x * r), 1 - 2 * (r * r + z * z)))
    return tilt, yaw


def dist(d: np.ndarray) -> np.ndarray:
    return np.sqrt((d * d).sum(axis=1))


def assess(
    y: np.ndarray,
    task: str = "short",
    stops: Sequence[tuple[int, int, int, float]] = (),
) -> dict[str, Any]:
    """Score a 96-column C engine trajectory on short/stand/long/cycle tasks."""
    status = y[:, 15].astype(int)
    hard = [
        s
        for flag, s in (
            (1, "limit"),
            (2, "fall"),
            (4, "support"),
            (8, "solver"),
            (16, "invalid"),
        )
        if np.any(status & flag)
    ]
    slip = sliding(y)
    if slip > 0.05:
        hard.append("slide")
    errors: set[str] = set()
    tilt, yaw = angles(y)
    side = support(y)
    pos = y[:, :2]
    result: dict[str, Any] = {
        "ticks": len(y),
        "tilt": float(max(tilt)),
        "slip": slip,
        "excess": float(abs(y[:, 64:78] - y[:, 78:92]).max()),
        "over_ticks": int(np.count_nonzero(status & 1)),
        "peak_displacement": float(dist(pos).max()),
        "final_x": float(pos[-1, 0]),
        "final_y": float(pos[-1, 1]),
        "final_yaw": float(np.degrees(yaw[-1])),
    }

    def check(condition: bool, label: str) -> None:
        if not condition:
            errors.add(label)

    def segment(i: int, j: int, end: int) -> tuple[int, float, float | None]:
        fwd = np.array([np.cos(yaw[i - 1]), np.sin(yaw[i - 1])])
        p = pos[i:j] - pos[i - 1]
        reach = np.flatnonzero(p @ fwd >= 0.03)
        changes = switches(side[i:j])
        check(len(reach) > 0 and int(reach[0]) < 75, "start")
        if len(reach) and changes == 0 and not side[i:j].any():
            hard.append("no_lift")
        halt = float(dist(pos[j : j + 100] - pos[j - 1]).max())
        check(halt <= 0.05, "brake")
        check(bool((y[end - 25 : end, 7:9] >= 0.2).all()), "both_feet")
        check(float(dist(pos[end - 25 : end] - pos[end - 26]).max()) <= 0.01, "settle")
        return changes, halt, float((reach[0] + 1) * 0.02) if len(reach) else None

    if task == "short":
        check(len(y) == 350, "truncated")
        if len(y) == 350:
            n, halt, start = segment(50, 250, 350)
            dx, dy = pos[249] - pos[49]
            turn = np.degrees(yaw[249] - yaw[49])
            check(float(dx) >= float(y[50:250, 94].sum()) * 0.02 * 0.4, "distance")
            check(n >= 4, "steps")
            check(abs(float(dy)) <= 0.12, "lateral")
            check(abs(float(turn)) <= 20, "heading")
            result.update(
                dx=float(dx),
                dy=float(dy),
                yaw=float(turn),
                alternations=n,
                stop=halt,
                onset=start,
            )
    elif task == "stand":
        check(len(y) == 30000, "truncated")
        check(result["tilt"] <= 12, "peak")
        check(result["peak_displacement"] <= 0.05, "drift")
        recovery = []
        for i in range(255, len(y) - 125, 500):
            bad = tilt[i : i + 125] > 4
            ok = np.flatnonzero(np.convolve(bad, np.ones(50), mode="valid") == 0)
            recovery.append(int(ok[0]) if len(ok) else 999)
        check(len(recovery) == 60 and max(recovery) <= 75, "recovery")
        result.update(
            recovered=sum(t <= 75 for t in recovery),
            worst_recovery_ticks=max(recovery, default=None),
        )
    elif task == "long":
        j = int(y[-1, 95])
        check(0 <= j <= 6050 and len(y) == j + 100, "distance")
        if j >= 0 and len(y) == j + 100:
            n, halt, _ = segment(50, j, j + 100)
            check(n >= 40, "steps")
            result.update(alternations=n, stop=halt, travel_s=0.02 * (j - 50))
        lat = float(abs(pos[:, 1]).max())
        ang = float(np.percentile(abs(np.degrees(yaw)), 95))
        check(lat <= 0.30, "lateral")
        check(ang <= 10, "heading")
        result.update(peak_lateral=lat, yaw95=ang, changes=switches(side))
    elif task == "cycle":
        phases = []
        brakes = []
        valid = 0
        for i, j, end, _ in stops:
            if end > len(y):
                break
            before = len(errors)
            n, halt, _ = segment(i, j, end)
            check(n >= 1, "steps")
            if not errors and not before:
                valid += 1
            phases.append(int(np.sum(y[j - 1, 7:9] >= 0.2)))
            brakes.append(halt)
        check(len(brakes) == 50, "truncated")
        if brakes:
            result.update(stop95=float(np.percentile(brakes, 95)), stop=max(brakes))
            check(result["stop95"] <= 0.03, "p95")
        result.update(single=phases.count(1), double=phases.count(2), prefix_ok=valid)
    else:
        raise ValueError(task)
    result.update(
        hard=sorted(set(hard)),
        errors=sorted(errors),
        success=not (hard or errors),
    )
    return result


def assess_motion(
    y: np.ndarray,
    segments: list[tuple[int, int, tuple[float, float, float]]],
) -> dict[str, Any]:
    """Score a single- or multi-segment omni-directional locomotion trajectory."""
    tilt, yaw = angles(y)
    mask = int(np.bitwise_or.reduce(y[:, 15].astype(int)))
    hard = [
        key
        for i, key in enumerate(["limit", "fall", "support", "solver", "invalid"])
        if mask & (1 << i)
    ]
    slip = sliding(y)
    if slip > 0.05:
        hard.append("slide")
    reasons: set[str] = set()
    details: list[dict[str, Any]] = []
    feet = support(y)
    pos = y[:, 0] + 1j * y[:, 1]
    local = np.diff(pos) * np.exp(-0.5j * (yaw[:-1] + yaw[1:]))
    for a, b, cmd in segments:
        if len(y) < b:
            break
        delta = local[a - 1 : b - 1].sum()
        steps = switches(feet[a:b])
        if steps < (4 if b - a == 200 else 2):
            reasons.add("steps")
        if abs(delta) > 0.03 and not feet[a:b].any():
            hard.append("no_lift")
        dis = [float(delta.real), float(delta.imag), float(yaw[b - 1] - yaw[a - 1])]
        gains: list[float | None] = []
        for q, d, k in zip(cmd, dis, ("vx", "vy", "w"), strict=True):
            if q:
                gain = float(d / (q * (b - a) * 0.02))
                if not 0.4 <= gain <= 1.8:
                    reasons.add(k)
                gains.append(gain)
            else:
                gains.append(None)
                bound = float(np.deg2rad(20)) if k == "w" else 0.15
                if abs(d) > bound:
                    reasons.add(k + "_drift")
        details.append({"actual": dis, "gain": gains, "steps": steps})
    j = segments[-1][1]
    stop: float | None = None
    if len(y) == j + 100:
        stop = float(abs(pos[j:] - pos[j - 1]).max())
        if stop > 0.05:
            reasons.add("brake")
        if not np.all(y[-25:, 7:9] >= 0.2):
            reasons.add("both_feet")
        if float(abs(pos[-25:] - pos[-26]).max()) > 0.01:
            reasons.add("settle")
    else:
        reasons.add("truncated")
    return {
        "hard": sorted(set(hard)),
        "errors": sorted(reasons),
        "success": not (hard or reasons),
        "segments": details,
        "ticks": len(y),
        "stop": stop,
        "slip": slip,
        "tilt": float(tilt.max()),
        "jump": float(abs(np.diff(y[:, 64:78], axis=0)).max(initial=0)),
        "over_ticks": int(np.count_nonzero(y[:, 15].astype(int) & 1)),
        "contact_frames": int(np.any(y[:, 9:11], axis=1).sum()),
    }


def regrade_long_walk_corridor(
    row: dict[str, Any],
    threshold: float = 0.5,
) -> dict[str, Any]:
    """Re-grade 10 m endurance walks under the registered 30 cm or 50 cm lateral corridor."""
    if threshold not in (0.3, 0.5):
        raise ValueError("Only the registered thresholds (0.3, 0.5) are allowed")
    result = row.copy()
    if row["task"] != "long":
        return result
    lat = row["peak_lateral"]
    if not math.isfinite(lat) or lat < 0:
        raise ValueError("invalid peak_lateral")
    errors = set(row["errors"])
    if lat > threshold:
        errors.add("lateral")
    else:
        errors.discard("lateral")
    result["errors"] = sorted(errors)
    result["success"] = not (errors or row["hard"])
    return result


def attach_dual_corridor_grade(row: dict[str, Any]) -> dict[str, Any]:
    """Attach both 50 cm official and 30 cm advanced lateral-corridor verdicts."""
    advanced = regrade_long_walk_corridor(row, 0.3)
    if row["task"] == "long" and (
        advanced["errors"] != row["errors"] or advanced["success"] != row["success"]
    ):
        raise ValueError("expected original 30 cm source record")
    return {
        **regrade_long_walk_corridor(row),
        "advanced30": advanced["success"],
        "original_errors": row["errors"],
    }
