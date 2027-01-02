"""End-to-end Pure-Fusion simulator CLI smoke tests and renderer imports."""

from __future__ import annotations

import importlib
import json
import subprocess
import sys

from policies.verify import REPO_ROOT


def test_sim_fusion_m03_nominal_walk_passes() -> None:
    proc = subprocess.run(
        [sys.executable, "-m", "sim", "--variant", "m03", "--task", "steady", "--require-pass"],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    payload = json.loads(proc.stdout)
    assert payload["policy"] == "fusion_v1"
    assert payload["variant"] == "m03"
    assert payload["passed"] is True
    assert payload["metrics"]["ticks"] == 350
    assert payload["metrics"]["hard"] == -1
    assert payload["metrics"]["fault"] == -1


def test_sim_fusion_m02_seat_passes() -> None:
    proc = subprocess.run(
        [sys.executable, "-m", "sim", "--variant", "m02", "--task", "seat", "--require-pass"],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    payload = json.loads(proc.stdout)
    assert payload["passed"] is True
    assert payload["metrics"]["handoff"] is True


def test_render_module_imports() -> None:
    for mod_name in ("sim.render.viewer", "sim.render.video"):
        assert importlib.import_module(mod_name) is not None
