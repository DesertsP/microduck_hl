"""Backward-compatible import helpers for archived research packages under ``research/``."""

from __future__ import annotations

import sys
import sysconfig
from pathlib import Path
from typing import Any

from .paths import REPO_ROOT, RESEARCH_ROOT, local_dir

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
    """Bind frozen ``research/lab`` module path globals to ``REPO_ROOT`` without editing frozen bytes."""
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


def install_pth(site_packages: Path | None = None) -> Path:
    """Write ``microduck_research.pth`` into the active environment's site-packages."""
    dest_dir = site_packages or Path(sysconfig.get_path("purelib"))
    pth = dest_dir / "microduck_research.pth"
    pth.write_text(f"{RESEARCH_ROOT.resolve()}\n", encoding="utf-8", newline="\n")
    return pth
