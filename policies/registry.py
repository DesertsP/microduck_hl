"""Catalog of frozen C policies and active command-supervisor variants (100% stdlib)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from .verify import FUSION_V1_DIR, NIGHT01_DIR, SUPERVISOR_DIR


@dataclass(frozen=True)
class PolicyEntry:
    id: str
    kind: str  # "policy" (frozen locomotion kernel) or "supervisor" (command-session wrapper)
    status: str
    path: Path
    description: str


def list_policies() -> tuple[PolicyEntry, ...]:
    """Return the canonical catalog separating frozen policy kernels from supervisor overlays."""
    return (
        PolicyEntry(
            id="fusion_v1",
            kind="policy",
            status="frozen-flagship",
            path=FUSION_V1_DIR,
            description=(
                "Joint push-recovery, rise, continuation, and seated-transfer C units "
                "(walk.c.gz + sit.c.gz + 12 locked G37 gains)."
            ),
        ),
        PolicyEntry(
            id="night01_main",
            kind="policy",
            status="frozen-v1-baseline",
            path=NIGHT01_DIR,
            description="First 12h challenge frozen walk + 8 standalone skills + shared constants.bin.",
        ),
        PolicyEntry(
            id="fusion_m02",
            kind="supervisor",
            status="active-supervisor",
            path=SUPERVISOR_DIR,
            description=(
                "Source-agnostic real-time command lease, lockout, and seat/rise handoff "
                "(policies/supervisor/command_supervisor.c) over fusion_v1."
            ),
        ),
        PolicyEntry(
            id="fusion_m03",
            kind="supervisor",
            status="active-rise-damping",
            path=SUPERVISOR_DIR,
            description=(
                "Fusion m02 supervisor + 95 ms predictive sagittal rise damping "
                "(policies/supervisor/rise_damping.c)."
            ),
        ),
    )
