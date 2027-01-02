"""Centralized repository path and external asset resolution.

Replaces scattered ``Path(__file__).resolve().parents[N]`` chains and hardcoded
sibling-repository paths (such as ``../microduck_deploy``) with a single,
environment-overridable source of truth.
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
RESEARCH_ROOT: Path = REPO_ROOT / "research"
SIM_ROOT: Path = REPO_ROOT / "sim"
POLICIES_ROOT: Path = REPO_ROOT / "policies"
REAL_ROOT: Path = REPO_ROOT / "real"
FUSION_MANUAL_ROOT: Path = REPO_ROOT / "fusion_manual"
DOCS_ROOT: Path = REPO_ROOT / "docs"
TESTS_ROOT: Path = REPO_ROOT / "tests"

EXPERIMENT01_ROOT: Path = RESEARCH_ROOT / "experiment01"
LAB_ROOT: Path = RESEARCH_ROOT / "lab"
FUSION_FROZEN_ROOT: Path = RESEARCH_ROOT / "fusion" / "frozen"
NIGHT01_POLICY_ROOT: Path = POLICIES_ROOT / "night01_main"


def local_dir() -> Path:
    """Resolve the ignored local asset directory (models, staged robot meshes)."""
    override = os.environ.get("MICRODUCK_LOCAL_DIR")
    if override:
        return Path(override).expanduser().resolve()
    return REPO_ROOT / "local"


def deploy_dir() -> Path:
    """Resolve the optional external hardware-deployment directory."""
    override = os.environ.get("MICRODUCK_DEPLOY_DIR")
    if override:
        return Path(override).expanduser().resolve()
    return REPO_ROOT.parent / "microduck_deploy"


def resolve_external(
    env_var: str,
    default_relative_to_parent: str,
    *,
    must_exist: bool = False,
) -> Path:
    """Resolve an optional external sibling artifact path with clear override semantics."""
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


def sysid_dir() -> Path:
    """Resolve the optional hardware sysid telemetry directory."""
    if override := os.environ.get("MICRODUCK_SYSID_DIR"):
        return Path(override).expanduser().resolve()
    return deploy_dir() / "out" / "sysid"


def q12_walk_source() -> Path:
    """Resolve the optional external Q12 reference ``native_walk.c`` path."""
    return resolve_external(
        "MICRODUCK_Q12_WALK_C",
        "microduck_deploy/out/share-q12-readonly/native_walk.c",
    )


def research_dir(name: str) -> Path:
    """Return the path to a named archived study under ``research/``."""
    return RESEARCH_ROOT / name
