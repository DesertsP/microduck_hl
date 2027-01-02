"""Control contract, filter profiles, observation schema, and verified physics loaders."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from policies.verify import PHYSICS_SHA256, sha256_file, verify_file_sha256, verify_local_assets

from ..paths import SIM_DIR, local_dir

OBS_DIM = 61
ACT_DIM = 14
CONTROL_HZ = 50
SIM_DT = 0.005
SUBSTEPS = 4

OBSERVATION_NAMES = (
    "base_ang_vel,projected_gravity,joint_pos,joint_vel,"
    "actions,command,head_command,body_command"
)


class ObservationSlices:
    """Named slices into the 61-element controller observation vector."""

    BASE_ANG_VEL = slice(0, 3)
    PROJECTED_GRAVITY = slice(3, 6)
    JOINT_POS = slice(6, 20)
    JOINT_VEL = slice(20, 34)
    PREV_ACTION = slice(34, 48)
    COMMAND = slice(48, 51)
    HEAD_COMMAND = slice(51, 55)
    BODY_COMMAND = slice(55, 61)


@dataclass(frozen=True)
class Profile:
    """Action scaling and first-order EMA low-pass filter coefficients.

    ``head`` and ``legs`` are EMA smoothing factors in ``(0, 1]`` where ``1.0``
    means direct passthrough (no low-pass filtering).
    """

    scale: float
    head: float
    legs: float


# Benchmark protocol keys are preserved verbatim ("export" = unfiltered passthrough
# used by pure C policies and raw ONNX export; "execution" = EMA-filtered ONNX profile).
PROFILES: dict[str, Profile] = {
    "export": Profile(1.0, 1.0, 1.0),
    "execution": Profile(1.0, 0.5, 0.7),
    "ft_direct": Profile(0.7, 1.0, 1.0),
    "ft_filtered": Profile(0.7, 0.5, 0.7),
}
PROFILE_UNFILTERED: Profile = PROFILES["export"]
PROFILE_EMA_FILTERED: Profile = PROFILES["execution"]


def load_physics_spec() -> dict[str, Any]:
    """Load the repository-pinned ``sim/physics.json`` specification (no private assets)."""
    return json.loads(verify_file_sha256(SIM_DIR / "physics.json", PHYSICS_SHA256))


def load_deployment_contract(local_root: Path | None = None) -> dict[str, Any]:
    """Load and validate the private ``local/model/deployment-contract.json`` bundle."""
    root = local_root or local_dir()
    verify_local_assets(root)
    model_dir = root / "model"
    contract: dict[str, Any] = json.loads((model_dir / "deployment-contract.json").read_bytes())
    meta: dict[str, Any] = json.loads((model_dir / "manifest.json").read_bytes())
    execution: dict[str, Any] = json.loads((model_dir / "deployment-execution.json").read_bytes())
    if not (
        sha256_file(model_dir / "policy.onnx") == meta["onnx_sha256"] == execution["model_sha256"]
        and meta["robot"]["servos"] == "hd1910"
        and meta["name"] == "velstand"
        and contract["control_hz"] == CONTROL_HZ
        and contract["onnx_metadata"]["observation_names"] == OBSERVATION_NAMES
        and contract["previous_action_observation"]
        == "raw_policy_output_before_scaling_and_filtering"
        and contract["normalization"] == "embedded_in_onnx_once"
        and contract["required_policy_settings"] == meta["required_policy_settings"]
    ):
        raise ValueError("Unexpected walk deployment contract")
    for name, settings in (
        ("export", contract["required_policy_settings"]),
        ("execution", execution),
    ):
        if PROFILES[name] != Profile(
            settings["action_scale"],
            settings["head_lowpass"],
            settings["legs_lowpass"],
        ):
            raise ValueError(f"Profile mismatch for {name}")
    return contract
