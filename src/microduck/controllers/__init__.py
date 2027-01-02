"""Native C controller bindings, Fusion manual/brake harness, and policy registry."""

from .manual import (
    ACTORS,
    BRAKE_ACTORS,
    ManualBench,
    compose_brake_bench_source,
    compose_manual_bench_source,
    compose_manual_overlay,
    pad_stream,
    score_manual,
)
from .native import NativeController
from .registry import PolicyEntry, list_policies

__all__ = [
    "ACTORS",
    "BRAKE_ACTORS",
    "ManualBench",
    "NativeController",
    "PolicyEntry",
    "compose_brake_bench_source",
    "compose_manual_bench_source",
    "compose_manual_overlay",
    "list_policies",
    "pad_stream",
    "score_manual",
]
