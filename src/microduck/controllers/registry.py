"""Registry of frozen and active C controller bundles in the repository."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from ..paths import FUSION_FROZEN_ROOT, FUSION_MANUAL_ROOT, NIGHT01_POLICY_ROOT


@dataclass(frozen=True)
class PolicyEntry:
    id: str
    status: str
    path: Path
    description: str


def list_policies() -> tuple[PolicyEntry, ...]:
    """Return the canonical catalog of shipped and active controller bundles."""
    return (
        PolicyEntry(
            id="night01_main",
            status="frozen-default",
            path=NIGHT01_POLICY_ROOT,
            description="First 12h challenge frozen walk/skill/rise C policy (default sim baseline).",
        ),
        PolicyEntry(
            id="fusion_frozen",
            status="frozen-offline",
            path=FUSION_FROZEN_ROOT,
            description="Joint push-recovery, rise, continuation, and seated-transfer C units (walk + sit).",
        ),
        PolicyEntry(
            id="fusion_manual_m02",
            status="active-manual",
            path=FUSION_MANUAL_ROOT,
            description="Hand-controller session/lease/handoff wrapper over frozen Fusion.",
        ),
        PolicyEntry(
            id="fusion_manual_m03",
            status="active-experimental",
            path=FUSION_MANUAL_ROOT,
            description="Manual Fusion + 95 ms predictive rise braking (m03).",
        ),
    )
