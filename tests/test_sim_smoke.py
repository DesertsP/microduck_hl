"""End-to-end simulator smoke test and renderer import verification."""

from __future__ import annotations

import importlib
import json
import subprocess
import sys

from policies.verify import REPO_ROOT


def test_sim_nominal_short_walk_passes() -> None:
    proc = subprocess.run(
        [sys.executable, "-m", "sim", "--require-pass"],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    payload = json.loads(proc.stdout)
    assert payload["passed"] is True
    code = payload["results"]["code"]
    assert code["ticks"] == 350
    assert code["mass_g"] == 820.0
    assert code["hard"] == []
    assert code["errors"] == []


def test_render_module_imports() -> None:
    for mod_name in (
        "sim.render.viewer",
        "sim.render.gallery",
        "sim.render.walk_gif",
        "sim.render.montage",
    ):
        assert importlib.import_module(mod_name) is not None
