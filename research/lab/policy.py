"""Policy boundary. Controllers see only obs[61] once per tick."""

import json
from dataclasses import dataclass

import numpy as np
import onnxruntime as ort

from .assets import LOCAL, digest, verify

NAMES = "base_ang_vel,projected_gravity,joint_pos,joint_vel,actions,command,head_command,body_command"


@dataclass(frozen=True)
class Profile:
    scale: float
    head: float
    legs: float


PROFILES = {
    "export": Profile(1, 1, 1),
    "execution": Profile(1, 0.5, 0.7),
    "ft_direct": Profile(0.7, 1, 1),
    "ft_filtered": Profile(0.7, 0.5, 0.7),
}


def load_bundle():
    verify()
    model = LOCAL / "model"
    c = json.loads((model / "deployment-contract.json").read_bytes())
    meta = json.loads((model / "manifest.json").read_bytes())
    exe = json.loads((model / "deployment-execution.json").read_bytes())
    if not (
        digest(model / "policy.onnx") == meta["onnx_sha256"] == exe["model_sha256"]
        and meta["robot"]["servos"] == "hd1910"
        and meta["name"] == "velstand"
        and c["control_hz"] == 50
        and c["onnx_metadata"]["observation_names"] == NAMES
        and c["previous_action_observation"]
        == "raw_policy_output_before_scaling_and_filtering"
        and c["normalization"] == "embedded_in_onnx_once"
        and c["required_policy_settings"] == meta["required_policy_settings"]
    ):
        raise ValueError("Unexpected walk contract")
    for name, settings in [
        ("export", c["required_policy_settings"]),
        ("execution", exe),
    ]:
        if PROFILES[name] != Profile(
            settings["action_scale"], settings["head_lowpass"], settings["legs_lowpass"]
        ):
            raise ValueError(name)
    return c


class Onnx:
    def __init__(self):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self.session = ort.InferenceSession(
            (LOCAL / "model/policy.onnx").read_bytes(),
            options,
            providers=["CPUExecutionProvider"],
        )
        for tensors, name, size in [
            (self.session.get_inputs(), "obs", 61),
            (self.session.get_outputs(), "actions", 14),
        ]:
            if len(tensors) != 1 or (
                tensors[0].name,
                tensors[0].shape,
                tensors[0].type,
            ) != (name, [1, size], "tensor(float)"):
                raise ValueError(name)

    def __call__(self, obs):
        return self.session.run(["actions"], {"obs": obs[None]})[0][0]


def fixed(obs):
    """Negative control. Holds home even in response to a walk command."""
    return np.zeros(14, dtype=np.float32)


class Adapter:
    def __init__(self, home, profile):
        self.home = home
        self.profile = profile
        self.previous = None
        self.raw = np.zeros(14, np.float32)
        self.alpha = np.full(14, profile.legs, dtype=float)
        self.alpha[5:9] = profile.head

    def observe(self, sensors, twist, head=(0,) * 4, body=(0,) * 6):
        obs = np.concatenate([sensors, self.raw, twist, head, body]).astype(np.float32)
        if obs.shape != (61,) or not np.isfinite(obs).all():
            raise ValueError("invalid observation")
        return obs

    def map(self, raw):
        raw = np.asarray(raw, dtype=np.float32)
        if raw.shape != (14,) or not np.isfinite(raw).all():
            raise ValueError("invalid action")
        self.raw = raw.copy()
        target = self.home + self.profile.scale * raw.astype(float)
        if self.previous is not None:
            target = self.alpha * target + (1 - self.alpha) * self.previous
        self.previous = target.copy()
        return target
