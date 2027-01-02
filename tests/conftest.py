"""Shared pytest configuration and legacy frozen-research path bindings."""

from __future__ import annotations

from microduck.compat import bind_legacy_lab_paths, enable_research_imports
from microduck.paths import local_dir

enable_research_imports()
bind_legacy_lab_paths()


def has_local_onnx_bundle() -> bool:
    """Return True when private staged ``local/model/policy.onnx`` is available."""
    loc = local_dir()
    return (loc / "model" / "policy.onnx").is_file() and (
        loc / "robot" / "scene_walk_backlash.xml"
    ).is_file()
