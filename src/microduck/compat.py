"""Backward-compatible import helpers for archived research packages under ``research/``."""

from __future__ import annotations

import sys
import sysconfig
from pathlib import Path
from typing import Any

from .paths import REPO_ROOT, RESEARCH_ROOT, deploy_dir, local_dir, resolve_external

LEGACY_RESEARCH_PACKAGES: tuple[str, ...] = (
    "advance",
    "brake",
    "experiment01",
    "flamingo",
    "fusion",
    "hop",
    "impulse",
    "lab",
    "q13",
    "reverse",
    "rise",
    "rr",
    "sit",
    "terrain",
    "v2",
)


def enable_research_imports(research_root: Path | None = None) -> Path:
    """Append ``research/`` to ``sys.path`` so legacy top-level imports keep working."""
    target = (research_root or RESEARCH_ROOT).resolve()
    target_str = str(target)
    if target.is_dir() and target_str not in sys.path:
        sys.path.append(target_str)
    return target


def bind_legacy_lab_paths() -> None:
    """Bind frozen ``research/lab`` and legacy research module path globals without editing frozen bytes."""
    enable_research_imports()
    import importlib

    assets_mod: Any = importlib.import_module("lab.assets")
    loc = local_dir()
    assets_mod.ROOT = REPO_ROOT
    assets_mod.LOCAL = loc
    assets_mod.LOCK = REPO_ROOT / "assets.lock.json"
    verify_fn: Any = getattr(assets_mod, "verify", None)
    if verify_fn is not None and hasattr(verify_fn, "__defaults__"):
        verify_fn.__defaults__ = (loc,)
    for mod_name in ("lab.policy", "lab.world"):
        if mod_name in sys.modules:
            mod: Any = sys.modules[mod_name]
            mod.LOCAL = loc

    # Bind frozen experiment01/skill_models.py & impulse/world.py external roots (shifted by research/).
    first_trial = resolve_external("MICRODUCK_FIRST_TRIAL_DIR", "microduck_first_trial/runtime69")
    for mod_name in ("experiment01.skill_models", "research.experiment01.skill_models"):
        try:
            sm_mod: Any = importlib.import_module(mod_name)
            sm_mod.ROOT = first_trial
        except ImportError:
            pass

    onnx_model = (
        loc / "model" / "policy.onnx"
        if (loc / "model" / "policy.onnx").is_file()
        else resolve_external(
            "MICRODUCK_HEURISTIC_MODEL",
            "microduck_heuristic/local/model/policy.onnx",
        )
    )
    for mod_name in (
        "impulse.world",
        "research.impulse.world",
        "impulse.suite",
        "research.impulse.suite",
        "sit.qcase",
        "research.sit.qcase",
    ):
        if mod_name in sys.modules:
            iw_mod: Any = sys.modules[mod_name]
            iw_mod.MODEL = onnx_model

    q13_sys = deploy_dir() / "sysid"
    for mod_name in ("q13.session", "research.q13.session"):
        if mod_name in sys.modules:
            q13_mod: Any = sys.modules[mod_name]
            q13_mod.SYS = q13_sys


def install_pth(site_packages: Path | None = None) -> Path:
    """Write ``microduck_research.pth`` exposing both repo root and ``research/``."""
    dest_dir = site_packages or Path(sysconfig.get_path("purelib"))
    pth = dest_dir / "microduck_research.pth"
    pth.write_text(
        f"{REPO_ROOT.resolve()}\n{RESEARCH_ROOT.resolve()}\n",
        encoding="utf-8",
        newline="\n",
    )
    return pth
