"""Centralized repository path and external asset resolution (L2 clean layout).

Eliminates scattered ``Path(__file__).resolve().parents[N]`` chains and hardcoded
sibling paths with a single, environment-overridable source of truth.
"""

from __future__ import annotations

import os
from pathlib import Path


def _find_repo_root() -> Path:
    env_root = os.environ.get("MICRODUCK_REPO_ROOT")
    if env_root:
        return Path(env_root).expanduser().resolve()
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "pyproject.toml").is_file() and (parent / "policies").is_dir():
            return parent
    return here.parents[2]


REPO_ROOT: Path = _find_repo_root()
SRC_ROOT: Path = REPO_ROOT / "src"
INCLUDE_ROOT: Path = REPO_ROOT / "include"
CSRC_ROOT: Path = REPO_ROOT / "csrc"
ENGINE_CSRC_ROOT: Path = CSRC_ROOT / "engine"
MANUAL_CSRC_ROOT: Path = CSRC_ROOT / "manual"
POLICIES_ROOT: Path = REPO_ROOT / "policies"
BENCHMARKS_ROOT: Path = REPO_ROOT / "benchmarks"
SIM_ROOT: Path = REPO_ROOT / "sim"
REAL_ROOT: Path = REPO_ROOT / "real"
DOCS_ROOT: Path = REPO_ROOT / "docs"
TESTS_ROOT: Path = REPO_ROOT / "tests"

NIGHT01_POLICY_ROOT: Path = POLICIES_ROOT / "night01_main"
FUSION_V1_POLICY_ROOT: Path = POLICIES_ROOT / "fusion_v1"


def local_dir() -> Path:
    """Resolve the ignored local asset directory (models, staged robot meshes)."""
    if override := os.environ.get("MICRODUCK_LOCAL_DIR"):
        return Path(override).expanduser().resolve()
    return REPO_ROOT / "local"


def deploy_dir() -> Path:
    """Resolve the optional external hardware-deployment directory."""
    if override := os.environ.get("MICRODUCK_DEPLOY_DIR"):
        return Path(override).expanduser().resolve()
    return REPO_ROOT.parent / "microduck_deploy"


def sysid_dir() -> Path:
    """Resolve the optional hardware sysid telemetry directory."""
    if override := os.environ.get("MICRODUCK_SYSID_DIR"):
        return Path(override).expanduser().resolve()
    return deploy_dir() / "out" / "sysid"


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
