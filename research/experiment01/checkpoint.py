"""Immutable milestone manifests; no vault access, never rewrite a run."""

import gzip
import hashlib
import json
import subprocess
import sys
from datetime import datetime
from pathlib import Path

BASE = Path("experiment01/checkpoints")


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def git(*args):
    return subprocess.check_output(["git", *args], text=True).strip()


def snapshot(label, batches, extra=()):
    if not label.isalnum():
        raise ValueError(label)
    out = BASE / label
    out.mkdir(exist_ok=False, parents=True)
    now = datetime.now().astimezone().isoformat(timespec="seconds")
    records = {
        "time": now,
        "branch": git("branch", "--show-current"),
        "commit": git("rev-parse", "HEAD"),
        "runs": {},
        "files": {},
    }
    arch = out / "data"
    filenames = (
        "rows.jsonl",
        "results.jsonl",
        "stats.jsonl",
        "history.jsonl",
        "summary.json",
        "advanced.json",
        "params.json",
        "design.json",
        "audit.jsonl",
        "fit.json",
        "collect.json",
    )
    for batch in batches:
        if not batch.replace("-", "").replace("_", "").isalnum() or batch == "vault":
            raise ValueError(batch)
        folder = Path("runs") / batch
        if not folder.is_dir():
            raise FileNotFoundError(batch)
        records["runs"][batch] = {}
        for key in filenames:
            path = folder / key
            if not path.exists():
                continue
            entry = {"sha256": digest(path), "bytes": path.stat().st_size}
            if key.endswith("jsonl"):
                with path.open("rb") as f:
                    entry["rows"] = sum(1 for _ in f)
            records["runs"][batch][key] = entry
            if key in (
                "history.jsonl",
                "summary.json",
                "advanced.json",
                "params.json",
                "design.json",
            ):
                extra = (*extra, path.relative_to("runs").as_posix())
    for item in extra:
        p = Path(item)
        if p.is_absolute() or ".." in p.parts or "vault" in p.parts:
            raise ValueError(item)
        data = (Path("runs") / p).read_bytes()
        file = arch / (item + ".gz")
        file.parent.mkdir(exist_ok=True, parents=True)
        file.write_bytes(gzip.compress(data, compresslevel=5, mtime=0))
        records["files"][item] = hashlib.sha256(data).hexdigest()
    (out / "manifest.json").write_text(
        json.dumps(records, indent=1, sort_keys=True) + "\n", encoding="utf8"
    )
    verify(label)
    print(label, now, records["commit"], len(records["files"]))


def verify(label, restore=False):
    folder = BASE / label
    manifest = json.loads((folder / "manifest.json").read_bytes())
    for item, sha in manifest["files"].items():
        p = Path(item)
        if p.is_absolute() or ".." in p.parts or "vault" in p.parts:
            raise ValueError(item)
        file = folder / "data" / (item + ".gz")
        data = gzip.decompress(file.read_bytes())
        if hashlib.sha256(data).hexdigest() != sha:
            raise ValueError(item)
        original = Path("runs") / p
        if original.exists():
            if digest(original) != sha:
                raise ValueError("local file differs: " + item)
        elif restore:
            original.parent.mkdir(exist_ok=True, parents=True)
            with original.open("xb") as f:
                f.write(data)
    for batch, record in manifest["runs"].items():
        for key, meta in record.items():
            path = Path("runs") / batch / key
            if path.is_file() and digest(path) != meta["sha256"]:
                raise ValueError(path)


if __name__ == "__main__":
    mode, label, *args = sys.argv[1:]
    if mode == "save":
        snapshot(
            label, [a for a in args if "/" not in a], [a for a in args if "/" in a]
        )
    elif mode in ("verify", "restore"):
        verify(label, mode == "restore")
    else:
        raise ValueError(mode)
