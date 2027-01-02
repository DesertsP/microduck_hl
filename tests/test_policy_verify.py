"""Tests for Fusion v1 cryptographic verification and policy/supervisor registry."""

from __future__ import annotations

import subprocess
import sys

from policies.registry import list_policies
from policies.verify import (
    POLICIES_DIR,
    REPO_ROOT,
    load_fusion_manifest,
    verify_fusion_freeze,
    verify_fusion_manifest,
    verify_g37_gains,
    verify_sim_assets,
)


def test_fusion_manifest_and_pinned_sim_assets() -> None:
    meta = verify_fusion_manifest()
    assert meta["id"] == "fusion_v1"
    assert meta["doubles"] == 3_837_565

    lock = load_fusion_manifest()
    assert "sim/engine/engine.c" in lock["files"]
    assert "policies/fusion_v1/constants.bin" in lock["files"]

    physics, sim_manifest, assets = verify_sim_assets()
    assert sim_manifest["id"] == "fusion_v1"
    assert len(physics["runtime_home_rad"]) == 14
    assert any(k.startswith("robot/") for k in assets)


def test_policies_verify_script_runs_isolated_stdlib() -> None:
    proc = subprocess.run(
        [sys.executable, "-I", "-B", "-S", str(POLICIES_DIR / "verify.py"), "--list"],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    assert "fusion_v1 matches frozen walk/sit C units" in proc.stdout
    assert "[policy" in proc.stdout
    assert "[supervisor" in proc.stdout


def test_registry_separates_fusion_policy_and_supervisors() -> None:
    entries = list_policies()
    assert {e.id for e in entries if e.kind == "policy"} == {"fusion_v1"}
    assert {e.id for e in entries if e.kind == "supervisor"} == {"fusion_m02", "fusion_m03"}
    for entry in entries:
        assert entry.path.is_dir()


def test_fusion_v1_and_g37_frozen_artifacts() -> None:
    walk, sit, lock = verify_fusion_freeze()
    assert len(walk) > 10_000_000
    assert len(sit) > 100_000
    assert len(lock["sources"]) == 2
    assert len(verify_g37_gains()) == 12
