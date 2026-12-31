"""Stage only pinned local data. Never execute code from other workspaces."""

import hashlib
import json
from pathlib import Path
import shutil
import tempfile

ROOT = Path(__file__).resolve().parents[1]
LOCAL = ROOT / "local"
LOCK = ROOT / "assets.lock.json"


def digest(path):
    data = path.read_bytes()
    if path.suffix == ".xml":
        data = data.replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def verify(directory=LOCAL):
    expected = json.loads(LOCK.read_bytes())
    for name, sha in expected.items():
        path = directory / name
        if not path.is_file() or digest(path) != sha:
            raise ValueError(
                f"Missing or modified {path}. Check source and run python -m lab.assets"
            )
    return digest(LOCK)


def stage(model, robot):
    if LOCAL.exists():
        verify()
        return
    with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
        target = Path(tmp) / "data"
        for name in json.loads(LOCK.read_bytes()):
            group, file = name.split("/", 1)
            src = {"model": model, "robot": robot}[group] / file
            dest = target / name
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(src, dest)
        verify(target)
        target.rename(LOCAL)


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--model", type=Path, default=ROOT.parent / "microduck-agent/run/hd1910"
    )
    ap.add_argument(
        "--robot",
        type=Path,
        default=ROOT.parent
        / "microduck-hd1910-ref/software/training/src/mjlab_microduck/robot/microduck",
    )
    args = ap.parse_args()
    stage(args.model, args.robot)
    print("Verified", LOCAL, verify())
