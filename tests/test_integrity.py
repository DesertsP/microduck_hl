"""Tests for cryptographic freeze verification, policy manifests, and README summary."""

from __future__ import annotations

import subprocess
import sys

from microduck.integrity import (
    load_night01_freeze_lock,
    verify_fusion_freeze,
    verify_g37_gains,
    verify_night01_policy,
    verify_sim_assets,
)
from microduck.paths import DOCS_ROOT, POLICIES_ROOT, REPO_ROOT


def test_night01_policy_and_pinned_c_engine() -> None:
    meta = verify_night01_policy()
    assert meta["id"] == "night01_main"
    assert meta["doubles"] == 3_837_565

    lock = load_night01_freeze_lock()
    assert len(lock["files"]) >= 7
    assert "csrc/engine/engine.c" in lock["files"]

    physics, sim_manifest, assets = verify_sim_assets()
    assert sim_manifest["id"] == "night01_main"
    assert len(physics["runtime_home_rad"]) == 14
    assert any(k.startswith("robot/") for k in assets)


def test_policies_verify_script_runs_isolated_stdlib() -> None:
    """``real/prepare.py`` invokes ``policies/verify.py`` under ``python -I -B -S``."""
    proc = subprocess.run(
        [sys.executable, "-I", "-B", "-S", str(POLICIES_ROOT / "verify.py")],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    assert "night01_main matches frozen C source" in proc.stdout
    assert "fusion_v1 matches frozen walk/sit C units" in proc.stdout


def test_fusion_v1_and_g37_frozen_artifacts() -> None:
    walk, sit, lock = verify_fusion_freeze()
    assert len(walk) > 10_000_000
    assert len(sit) > 100_000
    assert len(lock["sources"]) == 2

    gains = verify_g37_gains()
    assert len(gains) == 12


def test_readme_summary_script() -> None:
    proc = subprocess.run(
        [sys.executable, "-I", "-B", "-S", str(DOCS_ROOT / "check_readme.py")],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    assert "Code Policy seat: falls, completed 133/2688 (4.95%) 2523" in proc.stdout
    assert "Code Policy matched start: upright 252/252 (100%) median seconds 1.41" in proc.stdout
