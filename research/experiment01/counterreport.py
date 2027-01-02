"""Failure triage. Always count a pre-stop fall separately from a failed brake."""

import json
from collections import Counter
from pathlib import Path

from .failure import CAUSES
from .revision import grade


def summarize(src="runs/cases01", out="experiment01/evidence/cases01.json"):
    rows = [
        grade(json.loads(r))
        for r in (Path(src) / "stats.jsonl").read_text().splitlines()
    ]
    original = [
        json.loads(r) for r in Path("runs/ntest01/stats.jsonl").read_text().splitlines()
    ]
    repeats = {}
    for i, (name, vx) in CAUSES.items():
        old = next(
            r
            for r in original
            if r["seed"] == i and r["name"] == name and r["vx"] == vx
        )
        now = next(
            r
            for r in rows
            if r["seed"] == i and r["case"] == "exact" and r["policy"] == "original"
        )
        for field in (
            "ticks",
            "hard",
            "tilt",
            "slip",
            "final_x",
            "final_y",
            "final_yaw",
            "over_ticks",
        ):
            if now[field] != old[field]:
                raise ValueError((field, i))
        repeats[i] = {
            k: now[k]
            for k in (
                "ticks",
                "stop_at",
                "angle_stop",
                "phase",
                "first30",
                "t10",
                "hard",
                "errors",
                "max_delta",
                "delta_tick",
                "p99_delta",
                "start_changes",
            )
        }
    groups = {}
    effects = {}
    for i in (124021, 124125, 124094):
        a = [r for r in rows if r["seed"] == i]

        def flags(r):
            return {
                "fall": "fall" in r["hard"],
                "hard": bool(r["hard"]),
                "no_start": r["first30"] is None or r["first30"] >= 125,
                "missed": r["stop_at"] < 0,
                "passed": r["success"],
                "abrupt": r["max_delta"] > 0.5,
            }

        for policy in sorted({r["policy"] for r in a}):
            q = [r for r in a if r["policy"] == policy]
            for prefix in ("exact", "mirror", "near", "sense"):
                variants = [r for r in q if r["case"].startswith(prefix)]
                if not variants:
                    continue
                info = Counter()
                for r in variants:
                    info.update(flags(r))
                groups[f"{i}/{policy}/{prefix}"] = {"n": len(variants), **info}
            if policy == "original":
                effects[i] = {
                    r["case"]: [
                        r["first30"],
                        r["stop_at"],
                        r["ticks"],
                        r["hard"],
                        r["errors"],
                    ]
                    for r in q
                    if not r["case"].startswith(("sense", "near"))
                }
    result = {
        "n": len(rows),
        "repeats": repeats,
        "scenarios": groups,
        "interventions": effects,
    }
    Path(out).write_text(json.dumps(result, indent=1))
    for k, v in groups.items():
        if k.endswith("/near"):
            print(k, v["fall"], v["no_start"], v["passed"], v["abrupt"])
    print(len(rows))


if __name__ == "__main__":
    summarize()
