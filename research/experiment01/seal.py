"""One-way preregistration and disclosure, separated by a signed-off local Git node.
No selection workflow calls disclose. Source pins here are in addition to the original pins."""

import hashlib, json, sys, subprocess, platform
from datetime import datetime
from pathlib import Path
from importlib.metadata import version
from . import frozen, plan
from .build import compiler
from .simulator import deadline

ROOT = Path("experiment01")
LOCK = ROOT / "FROZEN.json"
PUBLIC = ROOT / "DISCLOSED.json"
TAG = "night01/frozen"
SCHEDULE = Path("runs/build/release-schedule.json")
# Fixed counts before disclosure. Every value is divided equally among four families.
SIZES = {
    "short16": 1024,
    "short20": 1024,
    "short12": 1024,
    "stand": 1024,
    "long16": 1024,
    "long20": 1024,
    "cycle": 1024,
    "omni": 768,
    "skill": 768,
    "stress": 256,
    "floor": 768,
    "lift": 768,
    "push": 128,
    "fault": 64,
}


def now():
    return datetime.now().astimezone().isoformat(timespec="seconds")


def git(*args):
    return subprocess.check_output(["git", *args], text=True).strip()


def record(path, obj):
    with path.open("x", encoding="utf8", newline="\n") as f:
        json.dump(obj, f, indent=2, sort_keys=True, ensure_ascii=False)
        f.write("\n")


def snapshot(folder):
    from . import skill_models

    pins = json.loads((ROOT / "pins.json").read_bytes())
    for f, digest in pins.items():
        if f != "commitment" and frozen.digest(Path(f)) != digest:
            raise ValueError(f)
    items = [
        ROOT / "PROTOCOL.md",
        ROOT / "REVISION-01.md",
        ROOT / "clock.json",
        ROOT / "pins.json",
        Path("CHALLENGE.md"),
        Path("docs/acceptance.md"),
        Path("uv.lock"),
        Path("assets.lock.json"),
    ]
    for d in [ROOT, Path("lab")]:
        items.extend(f for f in d.iterdir() if f.suffix in (".c", ".py", ".h"))
    items.extend(
        folder / name for name in ("controller.c", "constants.bin", "manifest.json")
    )
    assets = json.loads((ROOT / "evidence/skills.json").read_bytes())
    for label, info in assets.items():
        if skill_models.audit(label) != info:
            raise ValueError(label)
    items.append(ROOT / "evidence/skills.json")
    return {
        "inputs": {p.as_posix(): frozen.digest(p) for p in sorted(items)},
        # Preserve byte-level pins above and also enable Git checkout verification
        # on hosts with LF/CRLF translation. Never normalize binary artifacts.
        "lf_inputs": {
            p.as_posix():hashlib.sha256(p.read_bytes().replace(b"\r\n",b"\n")).hexdigest()
            for p in sorted(items) if p.suffix in (".py",".c",".h",".md",".json",".lock")
        },
        "compiler_sha256": frozen.digest(compiler()),
        "python": platform.python_version(),
        "dependencies": {p: version(p) for p in ["numpy", "mujoco", "onnxruntime"]},
        "commitment": pins["commitment"],
    }


def register(key):
    deadline()
    if LOCK.exists() or PUBLIC.exists():
        raise ValueError("already registered")
    folder = frozen.directory(key).resolve().relative_to(Path.cwd().resolve())
    if git(
        "status",
        "--porcelain",
        "--",
        "experiment01/*.c",
        "experiment01/*.h",
        "experiment01/*.py",
        "lab",
        "experiment01/release",
    ):
        raise RuntimeError(
            "commit the exact candidate and evaluator before registration"
        )
    frozen.open_package(folder)
    tracked = git("ls-files", "--", folder.as_posix()).splitlines()
    for name in ("controller.c", "constants.bin", "manifest.json"):
        assert (folder / name).as_posix() in tracked
    obj = snapshot(folder)
    obj.update(
        id=key,
        time=now(),
        candidate_commit=git("rev-parse", "HEAD"),
        branch=git("branch", "--show-current"),
        tasks=dict(plan.groups(SIZES)),
        sizes=SIZES,
        archive=True,
        primary="export",
        supplementary="execution",
        n=sum(n for _, n in plan.groups(SIZES)),
        rule="experiment01/PROTOCOL.md + REVISION-01.md + FINAL_PROTOCOL.md",
    )
    obj["inputs"]["experiment01/FINAL_PROTOCOL.md"] = frozen.digest(
        ROOT / "FINAL_PROTOCOL.md"
    )
    record(LOCK, obj)
    print(key, obj["n"], frozen.digest(LOCK))


def disclose():
    deadline()
    if PUBLIC.exists() or SCHEDULE.exists():
        raise RuntimeError("disclosure already exists")
    commit = git("rev-parse", TAG + "^{commit}")
    assert git("rev-parse", "HEAD") == commit
    assert git("rev-parse", TAG + ":night01/FROZEN.json") == git(
        "hash-object", str(LOCK)
    )
    obj = json.loads(LOCK.read_bytes())
    assert git("rev-parse", "HEAD^") == obj["candidate_commit"]
    assert obj["sizes"] == SIZES and obj["tasks"] == dict(plan.groups(SIZES))
    match = snapshot(frozen.directory(obj["id"]).resolve().relative_to(Path.cwd().resolve()))
    match["inputs"]["experiment01/FINAL_PROTOCOL.md"] = frozen.digest(
        ROOT / "FINAL_PROTOCOL.md"
    )
    for k, v in match.items():
        if v != obj[k]:
            raise ValueError(k)
    # Only disclosure reads the hidden bytes. Publicly reproduce the same schedule via replay.
    key = Path("runs/vault/heldout.bin").read_bytes()
    if len(key) != 32 or hashlib.sha256(key).hexdigest() != obj["commitment"]:
        raise ValueError("commitment")
    plan.create(SCHEDULE, frozen.directory(obj["id"]), key, SIZES)
    record(
        PUBLIC,
        dict(
            freeze=commit,
            lock=frozen.digest(LOCK),
            time=now(),
            key_hex=key.hex(),
            schedule=frozen.digest(SCHEDULE),
        ),
    )
    print(commit, frozen.digest(SCHEDULE))


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Assertions required")
    if len(sys.argv) == 3 and sys.argv[1] == "register":
        register(sys.argv[2])
    elif sys.argv[1:] == ["disclose"]:
        disclose()
    else:
        raise SystemExit("register KEY or disclose")
