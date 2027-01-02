"""Unified C-engine simulation stack for Microduck-HL.

Consolidates the flat-ground C rollout engine (``csrc/engine/engine.c``),
soft-mat/wood sole contact compliance, and full-body contact/push/seat lab
into one clean core layer with zero dependency on archived ``research/`` code.
"""

from .core import (
    MULTI,
    SINGLE,
    Config,
    Controller,
    Sim,
    assess_motion,
    callback,
    generate,
    inputs,
    rotation,
)
from .full_contact import (
    COMMANDS,
    FullContactLab,
    augment_full_body_contacts,
    full_contact_engine_source,
    push_commands,
    surface_profile,
)
from .terrain import KINDS, contact_profile, restore_feet, terrain_engine_source

__all__ = [
    "COMMANDS",
    "Config",
    "Controller",
    "FullContactLab",
    "KINDS",
    "MULTI",
    "SINGLE",
    "Sim",
    "assess_motion",
    "augment_full_body_contacts",
    "callback",
    "contact_profile",
    "full_contact_engine_source",
    "generate",
    "inputs",
    "push_commands",
    "restore_feet",
    "rotation",
    "surface_profile",
    "terrain_engine_source",
]
