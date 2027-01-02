"""Pure-stdlib C fragment composer for the Fusion v1 command supervisor (m02 / m03).

Shared downward dependency of both ``real/fusion/build_overlay.py`` and
``sim/rollouts/supervisor_bench.py`` so ``real/`` never imports ``sim/``.
"""

from __future__ import annotations

from pathlib import Path

SUPERVISOR_DIR: Path = Path(__file__).resolve().parent


def compose_supervisor_overlay(
    *,
    enable_rise_damping: bool = True,
    supervised_lease: bool = False,
) -> str:
    """Assemble the Fusion command-supervisor C fragment with C11 preprocessor switches."""
    defines: list[str] = []
    if enable_rise_damping:
        defines.append("#define MD_ENABLE_RISE_DAMPING 1")
    if supervised_lease:
        defines.append("#define MD_SUPERVISED_RISE_LEASE 1")
    parts: list[str] = [("\n".join(defines) + "\n") if defines else ""]
    if enable_rise_damping:
        parts.append((SUPERVISOR_DIR / "rise_damping.c").read_text(encoding="utf-8"))
    parts.append((SUPERVISOR_DIR / "command_supervisor.c").read_text(encoding="utf-8"))
    return "\n".join(parts)
