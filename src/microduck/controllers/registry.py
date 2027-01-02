"""Registry of first-class C controller bundles in Microduck-HL."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from ..paths import FUSION_V1_POLICY_ROOT, MANUAL_CSRC_ROOT, NIGHT01_POLICY_ROOT


@dataclass(frozen=True)
class PolicyEntry:
    id: str
    status: str
    path: Path
    description: str


def list_policies() -> tuple[PolicyEntry, ...]:
    """Return the canonical catalog of shipped C controller bundles."""
    return (
        PolicyEntry(
            id="fusion_v1",
            status="frozen-flagship",
            path=FUSION_V1_POLICY_ROOT,
            description="Joint push-recovery, rise, continuation, and seated-transfer C units (walk + sit + 12 G37 gains).",
        ),
        PolicyEntry(
            id="fusion_m02",
            status="active-manual",
            path=MANUAL_CSRC_ROOT,
            description="Hand-controller pad lease, lockout, and handoff wrapper (csrc/manual/manual.c) over fusion_v1.",
        ),
        PolicyEntry(
            id="fusion_m03",
            status="active-experimental",
            path=MANUAL_CSRC_ROOT,
            description="Fusion manual + 95 ms predictive sagittal rise braking (csrc/manual/brake.c).",
        ),
        PolicyEntry(
            id="night01_main",
            status="frozen-v1-baseline",
            path=NIGHT01_POLICY_ROOT,
            description="First 12h challenge frozen walk + 8 standalone skills + shared constants.bin.",
        ),
    )
