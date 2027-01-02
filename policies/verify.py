"""Verify the shared policy against the immutable first experiment."""
import hashlib
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parent.parent
ARCHIVE = ROOT / "research" / "experiment01"
POLICY = ROOT / "policies" / "night01_main"


def verify():
    lock = json.loads((ARCHIVE / "FROZEN.json").read_bytes())
    frozen = ARCHIVE / "release" / POLICY.name
    expected = lock["inputs"]
    for name in ("manifest.json", "controller.c", "constants.bin"):
        # Freeze keys retain the original directory name.
        key = "night01/release/" + POLICY.name + "/" + name
        data = (POLICY / name).read_bytes()
        digest = hashlib.sha256(data).hexdigest()
        if digest != expected[key] or data != (frozen / name).read_bytes():
            raise ValueError(f"Policy or archive changed: {name}")
    meta = json.loads((POLICY / "manifest.json").read_bytes())
    if meta["id"] != lock["id"] or meta["id"] != POLICY.name:
        raise ValueError("Policy ID mismatch")
    if (POLICY / "constants.bin").stat().st_size != meta["doubles"] * 8:
        raise ValueError("Constant count mismatch")
    return meta


if __name__ == "__main__":
    print(verify()["id"], "matches frozen C source, constants and manifest")
