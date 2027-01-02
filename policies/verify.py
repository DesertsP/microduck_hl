"""Verify frozen policy bundles (night01_main & fusion_v1) using stdlib only.

Safe to invoke under ``python -I -B -S policies/verify.py`` (no third-party imports).
"""

import gzip
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
POLICIES = ROOT / "policies"
NIGHT01 = POLICIES / "night01_main"
FUSION_V1 = POLICIES / "fusion_v1"


def _sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def verify_night01() -> dict:
    lock = json.loads((NIGHT01 / "frozen.lock.json").read_bytes())
    for rel, expected in lock["files"].items():
        path = ROOT / rel
        raw = path.read_bytes()
        if _sha256(raw) != expected and _sha256(raw.replace(b"\r\n", b"\n")) != expected:
            raise ValueError(f"Frozen asset changed: {rel}")
    meta = json.loads((NIGHT01 / "manifest.json").read_bytes())
    if meta["id"] != lock["id"] or meta["id"] != NIGHT01.name:
        raise ValueError("Policy ID mismatch")
    if (NIGHT01 / "constants.bin").stat().st_size != meta["doubles"] * 8:
        raise ValueError("Constant count mismatch")
    return meta


def verify_fusion_v1() -> dict:
    lock = json.loads((FUSION_V1 / "lock.json").read_bytes())
    walk = gzip.decompress((FUSION_V1 / "walk.c.gz").read_bytes())
    sit = gzip.decompress((FUSION_V1 / "sit.c.gz").read_bytes())
    if [_sha256(walk), _sha256(sit)] != lock["sources"]:
        raise ValueError("Fusion v1 C sources failed SHA-256 verification")
    gains_meta = json.loads((FUSION_V1 / "gains.json").read_bytes())
    if len(gains_meta["gains"]) != 12:
        raise ValueError("Expected 12 locked G37 gains in policies/fusion_v1/gains.json")
    constants_sha = _sha256((NIGHT01 / "constants.bin").read_bytes())
    if gains_meta["constants_sha256"] != constants_sha:
        raise ValueError("Shared constants.bin digest mismatch for fusion_v1")
    return {"id": "fusion_v1", "sources": len(lock["sources"]), "gains": len(gains_meta["gains"])}


def verify() -> dict:
    meta = verify_night01()
    verify_fusion_v1()
    return meta


if __name__ == "__main__":
    n01 = verify_night01()
    fv1 = verify_fusion_v1()
    print(f"{n01['id']} matches frozen C source, constants and manifest")
    print(f"{fv1['id']} matches frozen walk/sit C units and {fv1['gains']} locked gains")
