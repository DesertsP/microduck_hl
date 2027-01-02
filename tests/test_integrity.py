"""Tests for cryptographic freeze verification, policy manifests, and README recount."""

from __future__ import annotations

import subprocess
import sys

from microduck.integrity import (
    audit_night01_freeze,
    verify_fusion_freeze,
    verify_g37_gains,
    verify_night01_core_freeze,
    verify_night01_policy,
    verify_sim_assets,
)
from microduck.paths import DOCS_ROOT, POLICIES_ROOT, REPO_ROOT


def test_night01_policy_and_core_freeze() -> None:
    meta = verify_night01_policy()
    assert meta["id"] == "night01_main"
    assert meta["doubles"] == 3_837_565

    core_count = verify_night01_core_freeze()
    assert core_count >= 18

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


def test_fusion_and_g37_frozen_artifacts() -> None:
    walk, sit, lock = verify_fusion_freeze()
    assert len(walk) > 10_000_000
    assert len(sit) > 100_000
    assert len(lock["sources"]) == 2

    gains = verify_g37_gains()
    assert len(gains) == 12


def test_night01_full_audit_matches_core() -> None:
    audit = audit_night01_freeze()
    assert audit["total"] == 206
    assert audit["matched"] >= 190


def test_readme_recount_script() -> None:
    proc = subprocess.run(
        [sys.executable, "-I", "-B", str(DOCS_ROOT / "check_readme.py")],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    assert "Code Policy seat: falls, before rise, completed 133/2688 (4.95%)" in proc.stdout
    assert "matched start: upright 252/252 (100%) median seconds 1.41" in proc.stdout
