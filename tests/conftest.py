"""Shared pytest helpers for optional private local assets."""

from __future__ import annotations

from sim.paths import local_dir


def has_local_onnx() -> bool:
    """Return True when private staged ``local/model/policy.onnx`` is available."""
    return (local_dir() / "model" / "policy.onnx").is_file()
