"""Shared pytest helpers for Microduck-HL."""

from __future__ import annotations

from microduck.paths import local_dir


def has_local_onnx_bundle() -> bool:
    """Return True when private staged ``local/model/policy.onnx`` is available."""
    loc = local_dir()
    return (loc / "model" / "policy.onnx").is_file() and (
        loc / "robot" / "scene_walk_backlash.xml"
    ).is_file()
