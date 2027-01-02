"""Compose Fusion manual + m03 predictive rise-braking C units via preprocessor switches.

Replaces fragile string-replace source patching with clean C11 header includes
and explicit ``#define`` configuration flags.
"""

from __future__ import annotations

from pathlib import Path

from microduck.integrity import verify_fusion_freeze
from microduck.paths import FUSION_MANUAL_ROOT, local_dir

D: Path = FUSION_MANUAL_ROOT


def overlay(*, enable_brake: bool = True, supervised_lease: bool = False) -> str:
    """Build the manual controller C fragment with clean compile-time flags."""
    defines = []
    if enable_brake:
        defines.append("#define MD_ENABLE_RISE_BRAKE 1")
    if supervised_lease:
        defines.append("#define MD_SUPERVISED_RISE_LEASE 1")
    header = ("\n".join(defines) + "\n") if defines else ""
    parts = [header]
    if enable_brake:
        parts.append((D / "brake.c").read_text(encoding="utf-8"))
    parts.append((D / "manual.c").read_text(encoding="utf-8"))
    return "\n".join(parts)


def source() -> bytes:
    """Assemble the complete dual-mode (m02/m03) simulation benchmark translation unit."""
    frozen_walk, _, _ = verify_fusion_freeze()
    preamble = (
        "\n#define MD_RUNTIME_BRAKE_TOGGLE 1\n"
        "#define MD_FIELD_HANDOFF_RESET 1\n"
    )
    body = "\n".join(
        (
            preamble,
            (D / "brake.c").read_text(encoding="utf-8"),
            (D / "manual.c").read_text(encoding="utf-8"),
            (D / "bench.c").read_text(encoding="utf-8"),
        )
    )
    return frozen_walk + body.encode("utf-8")


if __name__ == "__main__":
    out_dir = local_dir() / "manual-board"
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "brake.c").write_bytes(source())
