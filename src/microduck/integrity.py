"""Cryptographic integrity verification for frozen policies, C engine, and robot assets."""

from __future__ import annotations

import gzip
import hashlib
import json
from pathlib import Path
from typing import Any

from .paths import (
    FUSION_V1_POLICY_ROOT,
    NIGHT01_POLICY_ROOT,
    REPO_ROOT,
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
    allow_lf_fallback: bool = False,
) -> bytes:
    """Read ``path`` and assert its SHA-256 equals ``expected``."""
    raw = path.read_bytes()
    check_data = (
        raw.replace(b"\r\n", b"\n")
        if (normalize_xml_newlines and path.suffix == ".xml")
        else raw
    )
    actual = sha256_bytes(check_data)
    if actual == expected:
        return raw
    if allow_lf_fallback and sha256_bytes(raw.replace(b"\r\n", b"\n")) == expected:
        return raw
    raise ValueError(
        f"SHA-256 mismatch for {path}: expected {expected[:16]}..., got {actual[:16]}..."
    )


def load_night01_freeze_lock() -> dict[str, Any]:
    """Load ``policies/night01_main/frozen.lock.json``."""
    return json.loads((NIGHT01_POLICY_ROOT / "frozen.lock.json").read_bytes())


def verify_night01_policy() -> dict[str, Any]:
    """Verify ``policies/night01_main`` and its pinned C engine inputs."""
    lock = load_night01_freeze_lock()
    for rel, expected in lock["files"].items():
        verify_file_sha256(REPO_ROOT / rel, expected, allow_lf_fallback=True)
    meta: dict[str, Any] = json.loads((NIGHT01_POLICY_ROOT / "manifest.json").read_bytes())
    if meta["id"] != lock["id"] or meta["id"] != NIGHT01_POLICY_ROOT.name:
        raise ValueError("Policy ID mismatch")
    if (NIGHT01_POLICY_ROOT / "constants.bin").stat().st_size != meta["doubles"] * 8:
        raise ValueError("Constant double count mismatch")
    return meta


def verify_sim_assets() -> tuple[dict[str, Any], dict[str, Any], dict[str, str]]:
    """Verify core simulation assets, pinned C engine, and ``night01_main`` bundle."""
    manifest = verify_night01_policy()
    assets: dict[str, str] = json.loads((REPO_ROOT / "assets.lock.json").read_bytes())
    for name, sha in assets.items():
        if name.startswith("robot/"):
            verify_file_sha256(SIM_ROOT / name, sha)

    physics: dict[str, Any] = json.loads(
        verify_file_sha256(SIM_ROOT / "physics.json", PHYSICS_SHA256)
    )
    return physics, manifest, assets


def verify_fusion_freeze() -> tuple[bytes, bytes, dict[str, Any]]:
    """Verify and decompress ``policies/fusion_v1/{walk,sit}.c.gz``."""
    lock: dict[str, Any] = json.loads((FUSION_V1_POLICY_ROOT / "lock.json").read_bytes())
    walk = gzip.decompress((FUSION_V1_POLICY_ROOT / "walk.c.gz").read_bytes())
    sit = gzip.decompress((FUSION_V1_POLICY_ROOT / "sit.c.gz").read_bytes())
    if [sha256_bytes(walk), sha256_bytes(sit)] != lock["sources"]:
        raise ValueError("Frozen fusion_v1 C sources failed SHA-256 verification")
    return walk, sit, lock


def verify_g37_gains() -> list[float]:
    """Verify ``policies/fusion_v1/gains.json`` and return the 12 locked G37 gains."""
    gains_meta: dict[str, Any] = json.loads((FUSION_V1_POLICY_ROOT / "gains.json").read_bytes())
    if gains_meta.get("source_lock_sha256") != G37_LOCK_SHA256:
        raise ValueError("Unexpected G37 lock provenance digest in gains.json")
    constants_sha = sha256_file(NIGHT01_POLICY_ROOT / "constants.bin")
    if gains_meta.get("constants_sha256") != constants_sha:
        raise ValueError("Shared constants.bin digest mismatch for fusion_v1")
    gains = [float(x) for x in gains_meta["gains"]]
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
