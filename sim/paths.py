"""Centralized repository and optional external asset paths for offline simulation."""

from __future__ import annotations

import os
from pathlib import Path

from policies.verify import (
    FUSION_V1_DIR,
    NIGHT01_DIR,
    POLICIES_DIR,
    REPO_ROOT,
    SIM_DIR,
    SUPERVISOR_DIR,
)

BENCHMARKS_DIR: Path = REPO_ROOT / "benchmarks"
SIM_ENGINE_DIR: Path = SIM_DIR / "engine"
SIM_ROLLOUTS_DIR: Path = SIM_DIR / "rollouts"
REAL_DIR: Path = REPO_ROOT / "real"
DOCS_DIR: Path = REPO_ROOT / "docs"
TESTS_DIR: Path = REPO_ROOT / "tests"


def local_dir() -> Path:
    """Resolve the ignored local private asset directory (optional ONNX baseline)."""
    if override := os.environ.get("MICRODUCK_LOCAL_DIR"):
        return Path(override).expanduser().resolve()
    return REPO_ROOT / "local"


def deploy_dir() -> Path:
    """Resolve the optional sibling hardware-deployment directory."""
    if override := os.environ.get("MICRODUCK_DEPLOY_DIR"):
        return Path(override).expanduser().resolve()
    return REPO_ROOT.parent / "microduck_deploy"


def resolve_external(
    env_var: str,
    default_relative_to_parent: str,
    *,
    must_exist: bool = False,
) -> Path:
    """Resolve an optional external sibling artifact path with explicit env override."""
    override = os.environ.get(env_var)
    candidate = (
        Path(override).expanduser().resolve()
        if override
        else (REPO_ROOT.parent / default_relative_to_parent).resolve()
    )
    if must_exist and not candidate.exists():
        raise FileNotFoundError(
            f"External path not found: {candidate}. Set {env_var} to override."
        )
    return candidate


def q12_walk_source() -> Path:
    """Resolve the optional external Q12 reference ``native_walk.c`` path."""
    return resolve_external(
        "MICRODUCK_Q12_WALK_C",
        "microduck_deploy/out/share-q12-readonly/native_walk.c",
    )


def sitstand_teacher_onnx() -> Path:
    """Resolve the optional external sitstand teacher ONNX model path."""
    if override := os.environ.get("MICRODUCK_SITSTAND_ONNX"):
        return Path(override).expanduser().resolve()
    base = resolve_external("MICRODUCK_FIRST_TRIAL_DIR", "microduck_first_trial/runtime69")
    matches = sorted((base / "packaging" / "models").glob("1c94934c*"))
    if len(matches) == 1:
        return matches[0] / "policy.onnx"
    return base / "packaging" / "models" / "1c94934c" / "policy.onnx"


__all__ = [
    "BENCHMARKS_DIR",
    "DOCS_DIR",
    "FUSION_V1_DIR",
    "NIGHT01_DIR",
    "POLICIES_DIR",
    "REAL_DIR",
    "REPO_ROOT",
    "SIM_DIR",
    "SIM_ENGINE_DIR",
    "SIM_ROLLOUTS_DIR",
    "SUPERVISOR_DIR",
    "TESTS_DIR",
    "deploy_dir",
    "local_dir",
    "q12_walk_source",
    "resolve_external",
    "sitstand_teacher_onnx",
]
