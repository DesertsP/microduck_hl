"""Exact Clopper-Pearson binomial bounds and paired bootstrap statistics (no SciPy)."""

from __future__ import annotations

from collections import Counter
from collections.abc import Sequence
from math import exp, lgamma, log, log1p
from typing import Any

import numpy as np

from .scoring import regrade_long_walk_corridor


def cdf(k: int, n: int, p: float) -> float:
    if k < 0:
        return 0.0
    if k >= n or p <= 0:
        return 1.0
    if p >= 1:
        return 0.0
    c = lgamma(n + 1)
    return sum(
        exp(c - lgamma(i + 1) - lgamma(n - i + 1) + i * log(p) + (n - i) * log1p(-p))
        for i in range(k + 1)
    )


def upper(k: int, n: int, alpha: float = 0.025) -> float:
    if not 0 <= k <= n or n <= 0:
        raise ValueError("invalid n")
    if k == n:
        return 1.0
    if k == 0:
        return 1 - alpha ** (1.0 / n)
    a, b = 0.0, 1.0
    for _ in range(50):
        p = (a + b) * 0.5
        if cdf(k, n, p) < alpha:
            b = p
        else:
            a = p
    return (a + b) * 0.5


def interval(k: int, n: int) -> list[float]:
    return [1.0 - upper(n - k, n), upper(k, n)]


def summary(rows: Sequence[dict[str, Any]], threshold: float = 0.5) -> dict[str, Any] | None:
    data = [regrade_long_walk_corridor(r, threshold) for r in rows]
    n = len(data)
    if not n:
        return None
    hard = sum(bool(r["hard"]) for r in data)
    k = sum(bool(r["success"]) for r in data)
    measures: dict[str, Any] = {}
    for key in (
        "ticks",
        "peak_displacement",
        "tilt",
        "slip",
        "onset",
        "stop",
        "stop95",
        "dx",
        "dy",
        "yaw",
        "peak_lateral",
        "yaw95",
        "final_x",
        "final_y",
        "final_yaw",
        "travel_s",
        "recovered",
        "excess",
        "over_ticks",
        "single",
        "double",
        "prefix_ok",
        "alternations",
    ):
        vals = np.array([r[key] for r in data if r.get(key) is not None])
        if not len(vals):
            continue
        measures[key] = {
            "n": len(vals),
            "median": float(np.median(vals)),
            "p95abs": float(np.percentile(abs(vals), 95)),
            "maxabs": float(abs(vals).max()),
        }
    return {
        "n": n,
        "pass": k,
        "rate": k / n,
        "ci95": interval(k, n),
        "hard": hard,
        "hard_counts": dict(Counter(x for r in data for x in r["hard"])),
        "errors": dict(Counter(x for r in data for x in r["errors"])),
        "measures": measures,
    }


def pairs(
    candidate: Sequence[dict[str, Any]],
    reference: Sequence[dict[str, Any]],
    threshold: float = 0.5,
) -> dict[str, Any]:
    def index(rows: Sequence[dict[str, Any]]) -> dict[tuple[Any, Any, Any], dict[str, Any]]:
        lookup = {
            (r["task"], r["vx"], r["seed"]): regrade_long_walk_corridor(r, threshold)
            for r in rows
        }
        if len(lookup) != len(rows):
            raise ValueError("duplicate seed")
        return lookup

    c, b = index(candidate), index(reference)
    if set(c) != set(b) or not c:
        raise ValueError("missing pairs")
    n = len(c)
    won = sum(c[k]["success"] and not b[k]["success"] for k in c)
    lost = sum(b[k]["success"] and not c[k]["success"] for k in c)
    both = sum(c[k]["success"] and b[k]["success"] for k in c)
    return {
        "n": n,
        "code_only": won,
        "onnx_only": lost,
        "both": both,
        "neither": n - won - lost - both,
        "difference": (won - lost) / n,
        "lower": interval(won, n)[0] - interval(lost, n)[1],
    }


def paired_bootstrap(
    rows: Sequence[dict[str, Any]],
    baseline: Sequence[dict[str, Any]],
    reps: int = 10000,
    random_seed: int = 2061,
    strict: bool = False,
) -> dict[str, Any]:
    keys = ["dx", "dy", "yaw", "stop", "tilt"]
    pairs(rows, baseline)
    b = {v["seed"]: v for v in baseline}
    if len(b) != len(baseline):
        raise ValueError("per speed only")
    valid = []
    for c in rows:
        r = b[c["seed"]]
        if c["family"] != r["family"]:
            raise ValueError("family")
        if c["ticks"] != 350 or r["ticks"] != 350:
            continue
        if strict and not (c["success"] and r["success"]):
            continue
        valid.append((c, r))
    if not valid:
        return {"n": 0, "missing": len(rows)}
    family = np.array([x[0]["family"] for x in valid])
    groups = [np.flatnonzero(family == g) for g in range(4)]
    data = np.array([[[a[k] for k in keys] for a in pair] for pair in valid])
    data[:, :, 1:] = abs(data[:, :, 1:])

    def reduce(a: np.ndarray) -> np.ndarray:
        dx = np.median(a[:, :, :, 0], axis=1)
        rest = np.percentile(a[:, :, :, 1:], 95, axis=1)
        return np.concatenate((dx[:, :, None], rest), axis=2)

    base = reduce(data[None])[0]
    rng = np.random.default_rng(random_seed)
    res = []
    for start in range(0, reps, 125):
        ix = np.concatenate(
            [rng.choice(g, (min(reps - start, 125), len(g))) for g in groups if len(g)],
            1,
        )
        res.append(reduce(data[ix]))
    samples = np.concatenate(res)
    diff = samples[:, 0] - samples[:, 1]

    def limits(a: np.ndarray) -> list[float]:
        return np.percentile(a, [2.5, 97.5]).tolist()

    out: dict[str, Any] = {
        "n": len(valid),
        "missing": len(rows) - len(valid),
        "family_n": list(map(len, groups)),
        "seed": random_seed,
        "resamples": reps,
    }
    for i, k in enumerate(keys):
        out[k] = {
            "code": float(base[0, i]),
            "onnx": float(base[1, i]),
            "diff": float(base[0, i] - base[1, i]),
            "ci95": limits(diff[:, i]),
        }
    if base[1, 0] >= 0.03:
        out["distance_ratio"] = float(base[0, 0] / base[1, 0])
        if (samples[:, 1, 0] >= 0.03).all():
            out["ratio_ci95"] = limits(samples[:, 0, 0] / samples[:, 1, 0])
    if base[1, 3] > 0:
        out["stop_reduction"] = float(1 - base[0, 3] / base[1, 3])
    return out
