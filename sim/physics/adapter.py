"""Observation assembly, action filtering, and lazy-ONNX policy protocol."""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path
from typing import Protocol

import numpy as np

from ..paths import local_dir
from .contract import ACT_DIM, OBS_DIM, Profile


class Policy(Protocol):
    """Pure 50 Hz controller contract: maps ``obs[61]`` to raw ``actions[14]``."""

    def __call__(self, obs: np.ndarray) -> np.ndarray: ...


class FixedPolicy:
    """Negative control that always holds the HOME joint posture."""

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        return np.zeros(ACT_DIM, dtype=np.float32)


class OnnxPolicy:
    """Optional ONNX baseline wrapper (lazy-imports ``onnxruntime`` on instantiation)."""

    def __init__(self, model_path: Path | None = None) -> None:
        import onnxruntime as ort

        path = model_path or (local_dir() / "model" / "policy.onnx")
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self.session = ort.InferenceSession(
            path.read_bytes(),
            options,
            providers=["CPUExecutionProvider"],
        )
        for tensors, name, size in (
            (self.session.get_inputs(), "obs", OBS_DIM),
            (self.session.get_outputs(), "actions", ACT_DIM),
        ):
            if len(tensors) != 1 or (
                tensors[0].name,
                tensors[0].shape,
                tensors[0].type,
            ) != (name, [1, size], "tensor(float)"):
                raise ValueError(f"Unexpected ONNX tensor signature for {name}")

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        out = self.session.run(["actions"], {"obs": obs[None]})[0][0]
        return np.asarray(out, dtype=np.float32)


class ObservationAdapter:
    """Assembles the 61-dim observation vector and applies action scaling & low-pass filtering."""

    def __init__(self, home: np.ndarray, profile: Profile) -> None:
        self.home = np.asarray(home, dtype=float)
        self.profile = profile
        self.previous: np.ndarray | None = None
        self.raw = np.zeros(ACT_DIM, dtype=np.float32)
        self.alpha = np.full(ACT_DIM, profile.legs, dtype=float)
        self.alpha[5:9] = profile.head

    def observe(
        self,
        sensors: np.ndarray,
        twist: Sequence[float],
        head: Sequence[float] = (0.0, 0.0, 0.0, 0.0),
        body: Sequence[float] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    ) -> np.ndarray:
        obs = np.concatenate([sensors, self.raw, twist, head, body]).astype(np.float32)
        if obs.shape != (OBS_DIM,) or not np.isfinite(obs).all():
            raise ValueError("Invalid 61-dim observation")
        return obs

    def map(self, raw: np.ndarray) -> np.ndarray:
        arr = np.asarray(raw, dtype=np.float32)
        if arr.shape != (ACT_DIM,) or not np.isfinite(arr).all():
            raise ValueError("Invalid 14-dim action")
        self.raw = arr.copy()
        target = self.home + self.profile.scale * arr.astype(float)
        if self.previous is not None:
            target = self.alpha * target + (1.0 - self.alpha) * self.previous
        self.previous = target.copy()
        return target
