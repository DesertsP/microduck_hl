"""Cryptographic integrity verification for frozen policies, physics, and archives."""

from __future__ import annotations

import gzip
import hashlib
import json
from pathlib import Path
from typing import Any

from .paths import (
    EXPERIMENT01_ROOT,
    FUSION_FROZEN_ROOT,
    LAB_ROOT,
    NIGHT01_POLICY_ROOT,
    REPO_ROOT,
    RESEARCH_ROOT,
    SIM_ROOT,
    local_dir,
)

PHYSICS_SHA256 = "774801df45376fffb80aa61336deeda8b8ee1317e06813993774fc9ed082d3d8"
G37_LOCK_SHA256 = "1c11ed161b8a790d2e77e1bce9de517d98cab14ec8edbf49652fafca37a0d087"


def sha256_bytes(data: bytes) -> str:
    """Return the hex SHA-256 digest of ``data``."""
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: Path, *, normalize_xml_newlines: bool = False) -> str:
    """Compute SHA-256 of ``path``, optionally normalizing CRLF in XML files."""
    data = path.read_bytes()
    if normalize_xml_newlines and path.suffix == ".xml":
        data = data.replace(b"\r\n", b"\n")
    return sha256_bytes(data)


def verify_file_sha256(
    path: Path,
    expected: str,
    *,
    normalize_xml_newlines: bool = False,
) -> bytes:
    """Read ``path`` and assert its SHA-256 equals ``expected``."""
    raw = path.read_bytes()
    check_data = raw.replace(b"\r\n", b"\n") if (normalize_xml_newlines and path.suffix == ".xml") else raw
    actual = sha256_bytes(check_data)
    if actual != expected:
        raise ValueError(
            f"SHA-256 mismatch for {path}: expected {expected[:16]}..., got {actual[:16]}..."
        )
    return raw


def load_night01_freeze_lock() -> dict[str, Any]:
    """Load ``research/experiment01/FROZEN.json``."""
    return json.loads((EXPERIMENT01_ROOT / "FROZEN.json").read_bytes())


def map_frozen_night01_path(freeze_key: str) -> Path:
    """Map an immutable key in ``FROZEN.json`` to its current repository location."""
    if freeze_key.startswith("night01/"):
        return EXPERIMENT01_ROOT / freeze_key.removeprefix("night01/")
    if freeze_key.startswith("lab/"):
        return LAB_ROOT / freeze_key.removeprefix("lab/")
    if freeze_key == "uv.lock":
        frozen_lock = EXPERIMENT01_ROOT / "uv.lock.frozen"
        return frozen_lock if frozen_lock.is_file() else REPO_ROOT / "uv.lock"
    return REPO_ROOT / freeze_key


def verify_night01_policy() -> dict[str, Any]:
    """Verify ``policies/night01_main`` against both ``FROZEN.json`` and its archive copy."""
    lock = load_night01_freeze_lock()
    expected = lock["inputs"]
    frozen_dir = EXPERIMENT01_ROOT / "release" / NIGHT01_POLICY_ROOT.name
    for name in ("manifest.json", "controller.c", "constants.bin"):
        key = f"night01/release/{NIGHT01_POLICY_ROOT.name}/{name}"
        data = verify_file_sha256(NIGHT01_POLICY_ROOT / name, expected[key])
        archive_data = (frozen_dir / name).read_bytes()
        if data != archive_data:
            raise ValueError(f"Policy archive mismatch for {name}")
    meta: dict[str, Any] = json.loads((NIGHT01_POLICY_ROOT / "manifest.json").read_bytes())
    if meta["id"] != lock["id"] or meta["id"] != NIGHT01_POLICY_ROOT.name:
        raise ValueError("Policy ID mismatch")
    if (NIGHT01_POLICY_ROOT / "constants.bin").stat().st_size != meta["doubles"] * 8:
        raise ValueError("Constant double count mismatch")
    return meta


def verify_sim_assets() -> tuple[dict[str, Any], dict[str, Any], dict[str, str]]:
    """Verify core simulation assets, frozen engine/scorers, and ``night01_main`` bundle."""
    lock = load_night01_freeze_lock()
    inputs = lock["inputs"]
    for key in (
        "assets.lock.json",
        "night01/engine.c",
        "night01/score.py",
        "night01/revision.py",
    ):
        verify_file_sha256(map_frozen_night01_path(key), inputs[key])

    assets: dict[str, str] = json.loads((REPO_ROOT / "assets.lock.json").read_bytes())
    for name, sha in assets.items():
        if name.startswith("robot/"):
            verify_file_sha256(SIM_ROOT / name, sha)

    physics: dict[str, Any] = json.loads(
        verify_file_sha256(SIM_ROOT / "physics.json", PHYSICS_SHA256)
    )
    manifest = verify_night01_policy()
    return physics, manifest, assets


def audit_night01_freeze() -> dict[str, Any]:
    """Audit every entry recorded in ``FROZEN.json['inputs']`` (supports LF fallback)."""
    lock = load_night01_freeze_lock()
    inputs: dict[str, str] = lock["inputs"]
    lf_inputs: dict[str, str] = lock.get("lf_inputs", {})
    matched: list[str] = []
    mismatched: list[str] = []
    for key, expected in inputs.items():
        path = map_frozen_night01_path(key)
        if not path.is_file():
            mismatched.append(key)
            continue
        raw = path.read_bytes()
        digest = sha256_bytes(raw)
        if digest == expected:
            matched.append(key)
            continue
        lf_expected = lf_inputs.get(key)
        if lf_expected and sha256_bytes(raw.replace(b"\r\n", b"\n")) == lf_expected:
            matched.append(key)
            continue
        mismatched.append(key)
    return {
        "total": len(inputs),
        "matched": len(matched),
        "mismatched": mismatched,
    }


def verify_night01_core_freeze() -> int:
    """Strictly verify all frozen runtime, policy, lab, lock, and spec inputs."""
    lock = load_night01_freeze_lock()
    inputs: dict[str, str] = lock["inputs"]
    lf_inputs: dict[str, str] = lock.get("lf_inputs", {})
    required_keys = [
        "CHALLENGE.md",
        "assets.lock.json",
        "docs/acceptance.md",
        "uv.lock",
        *(k for k in inputs if k.startswith("lab/")),
        *(k for k in inputs if k.startswith("night01/release/night01_main/")),
        "night01/engine.c",
        "night01/score.py",
        "night01/revision.py",
        "night01/simulator.py",
        "night01/omni.py",
    ]
    for key in required_keys:
        path = map_frozen_night01_path(key)
        raw = path.read_bytes()
        digest = sha256_bytes(raw)
        lf_expected = lf_inputs.get(key)
        if digest != inputs[key] and not (
            lf_expected and sha256_bytes(raw.replace(b"\r\n", b"\n")) == lf_expected
        ):
            raise ValueError(f"Frozen core input mismatch for {key} ({path})")
    return len(required_keys)


def verify_fusion_freeze() -> tuple[bytes, bytes, dict[str, Any]]:
    """Verify and decompress ``research/fusion/frozen/{walk,sit}.c.gz``."""
    lock: dict[str, Any] = json.loads((FUSION_FROZEN_ROOT / "lock.json").read_bytes())
    walk = gzip.decompress((FUSION_FROZEN_ROOT / "walk.c.gz").read_bytes())
    sit = gzip.decompress((FUSION_FROZEN_ROOT / "sit.c.gz").read_bytes())
    if [sha256_bytes(walk), sha256_bytes(sit)] != lock["sources"]:
        raise ValueError("Frozen fusion C sources failed SHA-256 verification")
    return walk, sit, lock


def verify_g37_gains() -> list[float]:
    """Verify ``research/v2/g37/original/lock.json`` and return the 12 frozen G37 gains."""
    lock_path = RESEARCH_ROOT / "v2" / "g37" / "original" / "lock.json"
    raw = verify_file_sha256(lock_path, G37_LOCK_SHA256)
    data = json.loads(raw)
    gains = [float(x) for x in data["sources"]["merged"][1]]
    if len(gains) != 12:
        raise ValueError(f"Expected 12 G37 gains, got {len(gains)}")
    return gains


def verify_local_assets(directory: Path | None = None) -> str:
    """Verify staged private assets in ``local/`` against ``assets.lock.json``."""
    target_dir = directory or local_dir()
    lock_path = REPO_ROOT / "assets.lock.json"
    expected: dict[str, str] = json.loads(lock_path.read_bytes())
    for name, sha in expected.items():
        path = target_dir / name
        if not path.is_file():
            raise FileNotFoundError(f"Missing local asset: {path}")
        verify_file_sha256(path, sha, normalize_xml_newlines=True)
    return sha256_file(lock_path)
