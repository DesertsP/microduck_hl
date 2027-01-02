"""End-to-end simulator smoke test, sync integrity, and repository/doc hygiene checks."""

from __future__ import annotations

import json
import subprocess
import sys

from microduck.eval.hygiene import audit_markdown_links, audit_repository
from microduck.paths import REPO_ROOT
from sim import action_sync, sync


def test_sim_generated_adapters_in_sync() -> None:
    assert sync.OUT.read_bytes() == sync.generate().encode("utf-8")
    assert action_sync.OUT.read_bytes() == action_sync.generate().encode("utf-8")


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


def test_active_markdown_links_zero_broken() -> None:
    assert audit_markdown_links(REPO_ROOT) == []


def test_repository_active_layer_hygiene() -> None:
    report = audit_repository(REPO_ROOT)
    assert report.active_sys_path_hacks == ()
    assert report.broken_active_links == ()
    assert "research" in report.top_level_dirs
    assert "src" in report.top_level_dirs
    assert "include" in report.top_level_dirs
    # No legacy research study directories should remain at the repository root.
    for moved in ("experiment01", "v2", "advance", "fusion", "impulse", "q13", "brake", "sit"):
        assert moved not in report.top_level_dirs
