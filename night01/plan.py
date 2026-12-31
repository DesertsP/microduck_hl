"""Deterministic per-family, per-task schedules. The practice key is public.
No discovery or reading of hidden materials in this module."""

import hashlib, json, sys
from pathlib import Path
from . import frozen, omni
from .getup_grid import SIDES


def seed(key, task, fam, index):
    buf = key + f"{task}/{fam}/{index}".encode()
    return int.from_bytes(hashlib.sha256(buf).digest()[:8], "little")


CORE = ("short16", "short20", "short12", "stand", "long16", "long20", "cycle")
SKILLS = (*frozen.SLOTS, "from_seated")
ROUTES = (*omni.SINGLE, *omni.MULTI)
WORLDS = (
    "LLegWeak",
    "RLegWeak",
    "lowSagFloor",
    "warm10",
    "ankleMount+1",
    "ankleMount-1",
    "jitter",
    "mixedFault",
)
MODES = (
    "floor",
    "lift",
    "push1",
    "push3",
    "push5",
    "push7",
    "block",
    "release",
    "missing",
    "interrupted",
    "stale",
    "write",
    "checksum",
    "deadline",
)
DEFAULT = ["code", "export", "execution"]


def groups(sizes):
    for group in CORE:
        if group in sizes:
            yield (group, sizes[group])
    if "omni" in sizes:
        for name in ROUTES:
            yield ("omni-" + name, sizes["omni"])
    for tag in ("skill", "stress"):
        if tag in sizes:
            for name in SKILLS:
                yield (tag + "-" + name, sizes[tag])
    for mode in MODES:
        tag = (
            mode
            if mode in ("floor", "lift")
            else "push"
            if mode.startswith("push")
            else "fault"
        )
        if tag in sizes:
            for side in SIDES:
                yield ("rise-" + side + "-" + mode, sizes[tag])


def batch(key, group, n, archive=True):
    assert n % 4 == 0 and n > 0
    cmd = None
    task = group.rstrip("0123456789")
    vx = int(group[-2:]) * 0.01 if task in ("short", "long") else 0.0
    if group.startswith("rise-"):
        task = "recovery"
        _, cmd, mode = group.split("-")
    elif "-" in group:
        category, cmd = group.split("-")
        task = "omni" if category == "omni" else "skill"
    cases = []
    for fam in range(4):
        idx = 0
        for j in range(n // 4):
            while True:
                i = seed(key, group, fam, idx)
                idx += 1
                if task not in ("recovery", "skill") or i % 4 == fam:
                    break
            policies = DEFAULT.copy()
            world = "nominal"
            if task == "short":
                policies += ["ft_direct", "ft_filtered", "fixed"]
            if task == "recovery":
                policies = ["code"]
            if task == "skill":
                if category == "stress":
                    world = WORLDS[(j + fam) % len(WORLDS)]
                policies = ["code"]
                if cmd == "crouch":
                    policies.append("roller")
                elif cmd not in ("idle_chest", "hop_stable"):
                    policies.append("export")
            cases.append(
                dict(
                    task=task,
                    group=group,
                    seed=i,
                    index=idx - 1,
                    family=fam,
                    vx=vx,
                    world=world,
                    command=cmd,
                    mode=mode if task == "recovery" else None,
                    policies=policies,
                    archive=bool(archive),
                )
            )
    return cases


def create(dest, directory, key, sizes, archive=True):
    cases = []
    for group, n in groups(sizes):
        cases.extend(batch(key, group, n, archive))
    assert (
        len({a["seed"] for a in cases}) == len(cases)
        and min(a["seed"] for a in cases) > 10000000
    )
    for i, c in enumerate(cases):
        c["id"] = f"r{i:06d}"
    d = dict(
        sizes=sizes,
        package=frozen.digest(Path(directory) / "manifest.json"),
        commitment=hashlib.sha256(key).hexdigest(),
        cases=cases,
    )
    with Path(dest).open("x") as f:
        json.dump(d, f)
    print(len(cases), sum(len(c["policies"]) for c in cases))


if __name__ == "__main__":
    prefix = sys.argv[1]
    key = hashlib.sha256(("practice/" + prefix).encode()).digest()
    create(
        Path("runs/build") / (prefix + ".json"),
        sys.argv[2],
        key,
        {
            k: int(v)
            for k, v in zip(
                (*CORE, "omni", "skill", "stress", "floor", "lift", "push", "fault"),
                sys.argv[3:],
                strict=True,
            )
            if int(v) > 0
        },
    )
