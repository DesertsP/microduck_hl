"""Tests for 10 m endurance lateral-corridor dual grading in ``sim.scoring``."""

from __future__ import annotations

from sim.scoring import attach_dual_corridor_grade, regrade_long_walk_corridor


def test_long_walk_corridor_reclassification() -> None:
    for x in (0.30, 0.3000001, 0.50, 0.5000001):
        for hard in ([], ["fall"], ["limit"]):
            for other in ([], ["distance"], ["heading", "steps"]):
                r = {
                    "task": "long",
                    "peak_lateral": x,
                    "hard": hard,
                    "errors": sorted(other + (["lateral"] if x > 0.3 else [])),
                    "success": not (hard or other or x > 0.3),
                }
                assert regrade_long_walk_corridor(r, 0.3) == r
                assert attach_dual_corridor_grade(r)["advanced30"] == r["success"]
                assert attach_dual_corridor_grade(r)["success"] == (
                    not (hard or other or x > 0.5)
                )
                assert regrade_long_walk_corridor(r)["hard"] == hard
                assert set(regrade_long_walk_corridor(r)["errors"]) - {"lateral"} == set(other)
                assert ("lateral" in r["errors"]) == (x > 0.3)


def test_non_long_tasks_unchanged() -> None:
    for name in ("short", "stand", "cycle"):
        row = {"task": name, "errors": ["lateral"], "success": False}
        assert regrade_long_walk_corridor(row) == row
