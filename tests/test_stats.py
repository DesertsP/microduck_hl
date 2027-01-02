"""Tests for Clopper-Pearson exact binomial bounds and paired bootstrap in ``sim.stats``."""

from __future__ import annotations

import pytest

from sim.stats import interval, paired_bootstrap, pairs


def test_exact_clopper_pearson_bounds() -> None:
    assert interval(0, 20)[1] == pytest.approx(0.16843347098)
    assert interval(10, 20)[0] == pytest.approx(0.27195784956)
    assert interval(10, 20)[1] == pytest.approx(0.72804215044)
    assert interval(1024, 1024)[1] == 1.0


def test_paired_comparison_and_bootstrap() -> None:
    a = [
        {
            "seed": i,
            "family": i % 4,
            "vx": 0.2,
            "task": "short",
            "success": True,
            "ticks": 350,
            "dx": 0.5,
            "dy": 0.03,
            "yaw": -0.6,
            "stop": 0.02,
            "tilt": 4,
        }
        for i in range(40)
    ]
    b = [dict(r, success=bool(i % 2), stop=0.03) for i, r in enumerate(a)]
    assert pairs(a, b)["code_only"] == 20
    assert paired_bootstrap(a, b, 200)["stop"]["ci95"][1] == pytest.approx(-0.01)
    assert paired_bootstrap(a, b, 200, strict=True)["n"] == 20
    with pytest.raises(ValueError):
        pairs(a, b[:-1])
