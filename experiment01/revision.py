"""User-approved revision 01. Reclassify identical complete records only."""

import math


def grade(row, threshold=0.5):
    if threshold not in (0.3, 0.5):
        raise ValueError("Only the registered thresholds are allowed")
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


def dual(row):
    advanced = grade(row, 0.3)
    if row["task"] == "long" and (
        advanced["errors"] != row["errors"] or advanced["success"] != row["success"]
    ):
        raise ValueError("expected original 30 cm source record")
    return {
        **grade(row),
        "advanced30": advanced["success"],
        "original_errors": row["errors"],
    }
