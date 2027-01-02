"""End-to-end simulator smoke test and L2 repository/doc hygiene checks."""

from __future__ import annotations

import json
import subprocess
import sys

from microduck.eval.hygiene import audit_markdown_links, audit_repository
from microduck.paths import REPO_ROOT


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


def test_repository_l2_architecture_hygiene() -> None:
    report = audit_repository(REPO_ROOT)
    assert report.active_sys_path_hacks == ()
    assert report.active_hardcoded_paths == ()
    assert report.broken_active_links == ()
    for expected in ("benchmarks", "csrc", "docs", "include", "policies", "real", "sim", "src", "tests"):
        assert expected in report.top_level_dirs
    for retired in (
        "research",
        "fusion_manual",
        "experiment01",
        "v2",
        "advance",
        "fusion",
        "impulse",
        "q13",
        "brake",
        "sit",
    ):
        assert retired not in report.top_level_dirs
