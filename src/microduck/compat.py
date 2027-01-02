"""Backward-compatible import helpers for archived research packages under ``research/``."""

from __future__ import annotations

import sys
import sysconfig
from pathlib import Path

from .paths import RESEARCH_ROOT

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


def install_pth(site_packages: Path | None = None) -> Path:
    """Write ``microduck_research.pth`` into the active environment's site-packages."""
    dest_dir = site_packages or Path(sysconfig.get_path("purelib"))
    pth = dest_dir / "microduck_research.pth"
    pth.write_text(f"{RESEARCH_ROOT.resolve()}\n", encoding="utf-8", newline="\n")
    return pth
